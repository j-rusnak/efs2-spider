"""Estimate tilt in the Spider Robot body frame and simulate kinematic feedback.
Use --demo level, walk, pulse or drift. Replay computes attitude and tilt rates.
Angular CLI inputs are degrees. No device access or actuator commands here.
"""
import argparse
import csv
import os
from math import degrees,radians
from attitude11 import read_raw,write_raw,pair_mount,calibrate
from rigid import rpy,angles,ZERO,I
from simulate11 import simulate,replay,write_output
from statics import require
from workspace import hip_caps
from workspace import estimates,read_limits
from step8 import cap


def show(trial):
    rows=trial.rows
    first,last=rows[0],rows[-1]
    deg=lambda v:' '.join('{:+.5f}'.format(degrees(x)) for x in v)
    print('Gyro startup bias in I (deg/s)  '+deg(trial.cal.bias))
    print('Time after calibration (s) {:.4f}   estimates {}'.format(last.t,len(rows)))
    print('Initial roll, pitch, relative yaw (deg)  '+deg(angles(first.fix.R)))
    print('Final   roll, pitch, relative yaw (deg)  '+deg(angles(last.fix.R)))
    print('First tilt correction in B (deg/s)        '+deg(first.cmd.correction))
    print('Last  tilt correction in B (deg/s)        '+deg(last.cmd.correction))
    peak=max(rows,key=lambda row:row.cmd.angle)
    print('Tilt error (deg)   start {:.5f}   peak {:.5f} at {:.3f} s   end {:.5f}'.format(
        degrees(first.cmd.angle),degrees(peak.cmd.angle),peak.t,degrees(last.cmd.angle)))
    print('Gyro-only updates from acceleration gate {}'.format(sum(r.fix.trust==0 for r in rows[1:])))
    if first.joints:
        print('Estimated knee angles (deg)     first       last')
        for leg in first.joints.angles:
            print('{:26}  {:+10.4f} {:+10.4f}'.format(
                leg,degrees(first.joints.angles[leg][1]),degrees(last.joints.angles[leg][1])))
        print('Peak instantaneous joint request {:.4f} deg/s'.format(
            degrees(max(abs(q) for r in rows for qd in r.joints.rates.values() for q in qd))))
        print('Minimum centered static margin {:.3f} mm'.format(min(r.margin for r in rows)))
        print('Minimum sampled singular value {:.3f} mm/rad'.format(min(r.joints.min_sigma for r in rows)))
        if first.joints.missing:
            print('Unknown travel bounds    '+', '.join(first.joints.missing))
        print('Simulated contacts and angular response. Projected inter-leg check. No force or servo dynamics model.')
    else:
        print('Estimator and indicative correction only. No contact or joint state inferred.')
    print('Heading is relative and can drift. No hardware commanded.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    src=p.add_mutually_exclusive_group()
    src.add_argument('--demo',choices=['level','walk','drift','pulse'])
    src.add_argument('--replay',metavar='RAW_CSV')
    src.add_argument('--test',action='store_true')
    m=p.add_mutually_exclusive_group()
    m.add_argument('--mount',type=float,nargs=3,metavar=('ROLL','PITCH','YAW'),help='R_BI ZYX angles in degrees')
    m.add_argument('--align',nargs=2,metavar=('LEVEL_CSV','NOSE_UP_CSV'),help='Fit mount from two static logs')
    p.add_argument('--ground-offsets',type=float,nargs=6,metavar=('LF','RF','LM','RM','LR','RR'),
                   help='Known signed floor offsets in mm, for the planted level demo only')
    p.add_argument('--heading',type=float,default=0.,help='Initial relative yaw (deg)')
    p.add_argument('--target',type=float,nargs=2,default=(0.,0.),metavar=('ROLL','PITCH'))
    p.add_argument('--start',type=float,nargs=2,metavar=('ROLL','PITCH'),help='Demo initial tilt')
    p.add_argument('--seconds',type=float,help='Demo duration after calibration')
    p.add_argument('--hz',type=float,help='Demo rate, default 100')
    p.add_argument('--lag',type=float,help='Demo angular rate lag in s, default 0.08')
    p.add_argument('--drift',type=float,help='Residual sensor Z bias in deg/s for drift demo, default 0.1')
    p.add_argument('--cal-time',type=float,default=2.,help='Stationary startup in s')
    p.add_argument('--max-dt',type=float,default=.1,help='Reject sample intervals longer than this')
    p.add_argument('--kf',type=float,default=2.,help='Gravity correction gain in 1/s')
    p.add_argument('--kt',type=float,default=2.,help='Chassis tilt gain in 1/s')
    p.add_argument('--cap',type=float,default=10.,help='Tilt correction magnitude bound, deg/s')
    p.add_argument('--accel-offset',nargs=3,type=float,help='Replay accelerometer biases in g')
    p.add_argument('--accel-gain',nargs=3,type=float,help='Replay gains after bias subtraction')
    lim=p.add_mutually_exclusive_group()
    lim.add_argument('--estimates',action='store_true',help='Provisional Step 6 travel bounds')
    lim.add_argument('--limits',help='Step 6 travel bounds CSV')
    p.add_argument('--min-sigma',type=float,help='Singularity threshold in mm/rad')
    p.add_argument('--speed',type=cap,nargs=3,metavar=('H','K','A'),help='deg/s or none')
    p.add_argument('--accel',type=cap,nargs=3,metavar=('H','K','A'),help='deg/s^2 or none')
    p.add_argument('--csv',metavar='FILE',help='New analysis CSV')
    p.add_argument('--raw-out',metavar='FILE',help='New demo sensor CSV')
    a=p.parse_args()
    if a.test:
        from test_spatial import run_all
        from test_step11 import run
        run_all()
        run()
        return 0
    try:
        case=a.demo or 'level'
        if a.replay or case in ('drift','pulse'):
            require(not (a.limits or a.estimates or a.speed or a.accel or a.min_sigma is not None),
                    'Joint checks apply to level and walk demos only')
        if a.replay:
            require(all(v is None for v in [a.raw_out,a.start,a.seconds,a.hz,a.lag,a.drift,a.ground_offsets]),
                    'Use demo options only with a simulation')
        else:
            require(not (a.accel_gain or a.accel_offset),'Accelerometer correction options are for replay')
            require(a.drift is None or case=='drift','Use --drift with --demo drift')
        for name in [a.csv,a.raw_out]:
            require(not name or not os.path.lexists(name),'Use new output filenames')
        if a.csv and a.raw_out:
            require(os.path.realpath(a.csv)!=os.path.realpath(a.raw_out),'Use distinct filenames')
        offset=a.accel_offset or ZERO
        gain=a.accel_gain or (1.,1.,1.)
        if a.align:
            mount=pair_mount(*(calibrate(list(read_raw(path)),a.cal_time,a.max_dt,offset,gain).mean_force
                               for path in a.align))
            print('Calculated sensor-to-body mount matrix')
            for row in mount:
                print('  '+' '.join('{:+.7f}'.format(x) for x in row))
        elif a.mount is not None:
            mount=rpy(*map(radians,a.mount))
        else:
            mount=I
            print('Assumed sensor axes aligned with body axes.')
        settings=dict(mount=mount,heading=radians(a.heading),desired=tuple(map(radians,a.target)),
                      kf=a.kf,kt=a.kt,cap=radians(a.cap),cal_time=a.cal_time,max_dt=a.max_dt)
        if a.replay:
            trial=replay(read_raw(a.replay),offset=offset,gain=gain,**settings)
        else:
            limits=hip_caps(read_limits(a.limits) if a.limits else estimates() if a.estimates else {})
            if a.estimates:
                print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
            for group in (a.speed,a.accel):
                if group:
                    require(all(v is None or 0.<v<float('inf') for v in group),'Use positive finite caps')
            trial=simulate(case,start=tuple(map(radians,a.start)) if a.start else None,
                duration=a.seconds,hz=100. if a.hz is None else a.hz,lag=.08 if a.lag is None else a.lag,
                drift=radians(.1 if a.drift is None else a.drift),limits=limits,
                speeds=a.speed,accels=a.accel,ground_offsets=a.ground_offsets,
                min_sigma=0. if a.min_sigma is None else a.min_sigma,**settings)
        show(trial)
        if a.raw_out:
            with open(a.raw_out,'x',encoding='utf-8',newline='') as fp:
                write_raw(fp,trial.raw)
        if a.csv:
            write_output(trial,a.csv)
        return 0
    except (ArithmeticError,ValueError,TypeError,OSError,csv.Error) as exc:
        p.error(str(exc))


if __name__=='__main__':
    raise SystemExit(main())
