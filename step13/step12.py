"""Step 12. Real-time control on a Jetson Nano and deterministic offline tests.
Default is a simulation. Use --monitor to preview Linux inputs. Hardware writes
require --write-pwm --supported and per-servo calibration, or separate isolated
--board setup with --prepare and --power-disconnected.
"""
import argparse
import csv
from math import radians, degrees, exp, sin, pi, isfinite
import time
from contextlib import ExitStack
from loop12 import (Controller, AlignedObserver, DEFAULT, CENTER, RELEASED,
                    LEGS, ZERO, I, angles, add, sub, mul, mv, mm, tr, dR, tilt,
                    orthogonal, offset_acceleration)
from statics import require
from simulate11 import virtual_sample
from attitude11 import calibrate, norm
from workspace import hip_caps
from workspace import read_limits, estimates
from servo12 import load, template
from jetson12 import inputs, live, board, PERIOD


class Log:
    def __init__(self,fp,order):
        self.w=csv.writer(fp) if fp else None
        self.order=order
        self.n=0
        self.last=None
        self.min_margin=float('inf')
        self.min_sigma=float('inf')
        self.peak=0.
        self.max_cost=0.
        self.states=[]
        if fp:
            hdr='t_s state lx ly rx ry pose_button stance static_margin_mm sigma_mm_rad compute_ms'.split()
            for name in ('estimate','requested','tilt_corr_rate','plan'):
                if name=='tilt_corr_rate':
                    hdr+=['corr_'+s+'_deg_s' for s in 'xyz']
                elif name=='requested':
                    hdr+=['requested_roll_deg','requested_pitch_deg','requested_yaw_rate_deg_s']
                else:
                    hdr+=[name+'_'+s+'_deg' for s in ('roll','pitch','yaw')]
            hdr+=['plan_'+x+'_mm' for x in 'xyz']
            hdr+=[s+'_rad_s' for s in ('wx','wy','wz')]+[s+'_mm_s' for s in ('vx','vy','vz')]
            hdr+=[l+'_'+j+unit for unit in ('_deg','_ticks') for l,j in order]
            self.w.writerow(hdr)

    def record(self,f,pad,cost):
        self.n+=1
        self.last=f
        self.max_cost=max(self.max_cost,cost)
        if not self.states or f.state!=self.states[-1]:
            self.states.append(f.state)
        if f.margin is not None:
            self.min_margin=min(self.min_margin,f.margin)
            self.peak=max(self.peak,degrees(tilt_from_angles(f.measured)))
        self.min_sigma=min(self.min_sigma,f.sigma)
        if self.w:
            row=[f.t,f.state,*pad[:4],int(pad.pose),' '.join(f.stance),f.margin,f.sigma,cost*1.e3]
            if f.pose:
                row.extend(map(degrees,f.measured+f.requested[:2]))
                row.append(degrees(f.requested[2]))
                row.extend(map(degrees,f.correction+angles(f.pose.R)))
                row+=list(f.pose.p)+list(f.twist)
            else:
                row+=[None]*21
            row+=[degrees(f.q[k]) for k in self.order]+[f.pulses.get(k) for k in self.order]
            self.w.writerow(row)

    def short(self,f):
        if f.pose:
            r,p,y=map(degrees,f.measured)
            return ('{:.2f} s {}  IMU r,p,y {:+.2f} {:+.2f} {:+.2f} deg  '
                    'support {}   k_LM {:+.2f} k_RM {:+.2f} deg').format(
                    f.t,f.state,r,p,y,' '.join(f.stance),degrees(f.q['LM','k']),degrees(f.q['RM','k']))
        return '{:.2f} s {}  k {:+.3f} a {:+.3f} deg'.format(f.t,f.state,*[degrees(f.q[k]) for k in self.order])

    def show(self,c):
        if not self.n:
            print('No active control frames.')
            return
        print('States', ' / '.join(self.states[:14]))
        print(self.short(self.last))
        print('{} frames, {} joint requests, {} swing groups'.format(self.n,self.n*len(self.order),c.lifts))
        if self.last.pose:
            print('Min projected support {:.3f} mm, max estimated tilt {:.3f} deg'.format(self.min_margin,self.peak))
        print('Min sigma {:.3f} mm/rad, peak sampled speed {:.2f} deg/s, peak sampled acceleration {:.2f} deg/s^2'.format(
            self.min_sigma,c.check.peak_speed,c.check.peak_accel))
        print('Longest measured processing time {:.3f} ms on this host'.format(1000*self.max_cost))


def tilt_from_angles(q):
    from rigid import rpy
    return tilt(rpy(*q))


def program(t,bench):
    """Scripted controls for the dry run. Both sticks return to center."""
    if bench:
        return CENTER._replace(ly=-.8*sin(pi*(t-1.)/3.)) if 1.<t<4. else (
            CENTER._replace(lx=.6*sin(pi*(t-5.)/3.)) if 5.<t<8. else CENTER)
    if .5<=t<7.5:
        return CENTER._replace(ly=-.90,rx=-.55 if t>=2. else 0.)
    if 10.<=t<12.:
        return CENTER._replace(pose=True,lx=-.55,ly=-.38,ry=-.65)
    return CENTER


def demo(c,log,seconds=16.,imu_mm=None,kf=2.,callback=None):
    """A virtual 50 Hz loop. Idealized joint tracking, fixed contacts and
    first-order body angular-rate response. Independent scripted rate disturbance.
    """
    dt=PERIOD
    R=I
    w=alpha=vel=ZERO
    accel=ZERO
    n=int(round(seconds/dt))
    if not c.bench:
        samples=[virtual_sample(-2.+j*dt,I,ZERO) for j in range(101)]
        obs=AlignedObserver(calibrate(samples),imu_mm,kf=kf,max_dt=.04)
    c.step(-dt,RELEASED)
    for j in range(n+1):
        t=j*dt
        pad=program(t,c.bench)
        if j and not c.bench:
            off=offset_acceleration(imu_mm or ZERO,w,alpha)
            raw=virtual_sample(t,R,w,acc_W=add(accel,mv(R,off)))
        start=time.perf_counter()
        if c.bench:
            f=c.step(t,pad)
        else:
            if j:
                obs.step(raw)
            f=c.step(t,pad,obs.fix.R)
        log.record(f,pad,time.perf_counter()-start)
        if callback:
            callback(f)
        if not c.bench:
            # A short uncommanded roll/pitch rate. This does not alter the planned pose.
            force=(radians(7),radians(-4),0.) if 3.<=t<3.4-1.e-9 else ZERO
            change=mul(1.-exp(-dt/.08),sub(add(f.twist[:3],force),w))
            alpha=mul(1./dt,change)
            w=add(w,change)
            R=orthogonal(mm(R,dR(w,dt)))
            v=mv(f.pose.R,f.twist[3:])
            accel=mul(1./dt,sub(v,vel))
            vel=v


def parse(argv=None):
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    g=p.add_mutually_exclusive_group()
    g.add_argument('--demo',action='store_true',help='Simulated IMU and sticks (default)')
    g.add_argument('--monitor',action='store_true',help='Use Linux inputs. Preview unless --write-pwm.')
    g.add_argument('--list-inputs',action='store_true')
    g.add_argument('--test',action='store_true',help='Offline integration tests')
    g.add_argument('--test-all',action='store_true',help='Include all earlier calculations')
    g.add_argument('--template',metavar='FILE',help='Create an empty calibration CSV')
    g.add_argument('--board',type=lambda x:int(x,0),metavar='ADDRESS',help='Inspect PCA9685. Example 0x40')
    g.add_argument('--check',action='store_true',help='Check an actuator map without running')
    p.add_argument('--bench',choices=LEGS,help='Only k,a on a supported fixture. No IMU required.')
    p.add_argument('--cal',metavar='CSV',help='Measured and guarded actuator map')
    lim=p.add_mutually_exclusive_group()
    lim.add_argument('--estimates',action='store_true',help='Provisional k,a limits only, no powered use')
    lim.add_argument('--limits',help='Optional Step 6 CSV for additional joint guards')
    p.add_argument('--csv',help='New telemetry CSV')
    p.add_argument('--seconds',type=float,help='Window after startup including waiting for L1')
    p.add_argument('--device',help='Linux evdev path')
    p.add_argument('--right-axes',nargs=2,choices=('ABS_RX','ABS_RY','ABS_Z','ABS_RZ'),default=['ABS_RX','ABS_RY'])
    p.add_argument('--bus',type=int,help='Linux I2C adapter index')
    p.add_argument('--imu',type=lambda x:int(x,0),choices=[0x68,0x69],default=0x68)
    p.add_argument('--imu-mm',type=float,nargs=3,metavar=('X','Y','Z'),help='p_BI mm, aligned axes')
    p.add_argument('--wake',action='store_true',help='Allow temporary MPU wake on an IMU preview or run')
    p.add_argument('--write-pwm',action='store_true',help='Explicitly enable dedicated calibrated PCA outputs with L1')
    p.add_argument('--supported',action='store_true',help='Confirm independent support, physical cutoff and neutral joints')
    p.add_argument('--prepare',metavar='PRESCALE',type=int,help='Set dedicated board prescale with servo power disconnected')
    p.add_argument('--power-disconnected',action='store_true')
    p.add_argument('--frame',choices=('body','world'),default='body')
    p.add_argument('--gait',choices=('wave','ripple','tripod'),default='ripple')
    for option,val,unit in [
        ('period',6.,'s per gait cycle'),('lift',12.,'mm'),('speed',4.,'mm/s maximum'),
        ('turn',1.,'deg/s maximum'),('ramp',6.,'mm/s^2'),('turn-ramp',2.,'deg/s^2'),
        ('dead',.12,'normalized stick dead zone'),('kt',2.,'1/s tilt rate gain'),
        ('kf',2.,'1/s observer gain'),('cap',5.,'deg/s maximum tilt rate'),
        ('tilt-req',2.,'deg requested tilt'),('tilt-limit',5.,'deg planned tilt bound'),
        ('abort-tilt',10.,'deg measured tilt stop'),('rise',5.,'mm rise or bench displacement per axis'),
        ('rise-rate',4.,'mm/s vertical or bench cap'),('sigma',5.,'mm/rad min singular value'),
        ('margin',10.,'mm min projected support margin')]:
        p.add_argument('--'+option,default=val,type=float,help=unit+' (default %(default)s)')
    a=p.parse_args(argv)
    if a.seconds is None:
        a.seconds=30. if a.monitor else 16.
    require(.02<=a.seconds<=3600. and 0.<=a.kf<25,'Invalid duration or filter gain')
    require(not a.write_pwm or (a.monitor and a.cal and a.supported and a.bus is not None and not a.estimates),
            'PWM requires --monitor --cal FILE --bus N --supported and no --estimates')
    require(a.prepare is None or (a.board is not None and a.power_disconnected),
            'Setup requires --board and --power-disconnected')
    require(not a.monitor or (a.device and (a.bench or a.bus is not None)),
            'Monitor needs --device, plus --bus for the IMU')
    require(not a.wake or (a.monitor and not a.bench),'--wake needs the full IMU monitor')
    require(a.imu_mm is None or (not a.bench and all(isfinite(x) for x in a.imu_mm)),
            'Supply three finite IMU offsets in full-body mode')
    require(not a.check or a.cal,'--check needs --cal')
    return a


def main(argv=None):
    try:
        a=parse(argv)
        if a.test or a.test_all:
            if a.test_all:
                from test_spatial import run_all
                from test_step11 import run
                run_all()
                run()
            from test_loop12 import run
            run()
            return 0
        if a.list_inputs:
            inputs()
            return 0
        if a.board is not None:
            board(a)
            return 0
        if a.template:
            template(a.template,a.bench)
            return 0
        s=DEFAULT._replace(**{k:(radians(getattr(a,k)) if k in
            ('turn','turn_ramp','cap','tilt_req','tilt_limit','abort_tilt') else getattr(a,k)) for k in DEFAULT._fields})
        cal=load(a.cal,a.bench) if a.cal else None
        limits=hip_caps(estimates() if a.estimates else read_limits(a.limits) if a.limits else {})
        ctrl=Controller(s,a.bench,cal,limits)
        if not a.bench:
            from leg_guard15 import describe
            print(describe(ctrl.check.guard.data))
        if cal:
            print('Validated {} joint rows for boards {}.'.format(len(cal),
                  ', '.join(hex(i) for i in sorted({v.address for v in cal.values()}))))
        else:
            print('Angle preview only. No servo calibration, PWM widths left blank.')
        if a.estimates:
            print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
        if a.check:
            ctrl.check.check(dict.fromkeys(ctrl.check.order,0.),PERIOD)
            for key in ctrl.check.order:
                m=cal[key]
                print('{}.{}  {:#04x} ch{:02d}  zero {} ticks   slopes {:.4f}, {:.4f} ticks/deg'.format(
                    *key,m.address,m.channel,m.zero,(m.left-m.zero)/m.lo,(m.right-m.zero)/m.hi))
            print('Neutral frame accepted. Wiring and measurements still require physical verification.')
            return 0
        if not a.bench:
            print('Aligned IMU. Lever-arm correction '+('disabled.' if not a.imu_mm else 'mm '+str(a.imu_mm)))
        print('POWERED TEST. L1 activates output.' if a.write_pwm else
              'PREVIEW. No PCA9685 output.' if a.monitor else 'OFFLINE. No devices opened.',flush=True)
        with ExitStack() as stack:
            fp=stack.enter_context(open(a.csv,'x',encoding='utf-8',newline='')) if a.csv else None
            log=Log(fp,ctrl.check.order)
            if a.monitor:
                live(a,ctrl,log)
            else:
                demo(ctrl,log,a.seconds,a.imu_mm,a.kf)
            log.show(ctrl)
            if not a.bench:
                print(ctrl.check.guard.report())
        return 0
    except KeyboardInterrupt:
        print('Stopped by operator.')
        return 130
    except (ValueError,ArithmeticError,TypeError,OSError,ImportError,csv.Error,AttributeError) as e:
        import sys
        print('Stopped. '+str(e),file=sys.stderr)
        return 2


if __name__=='__main__':
    raise SystemExit(main())
