"""Step 10. Simulate a velocity command, DualSense sticks or a known command route.
Positions use mm. Rates in the console use mm/s and degrees/s. No servo access.
"""
import argparse
import csv
from math import degrees, radians, hypot
import time

from direction import axis, sticks, in_body, center, plan, landings, Constant
from stance import read_json
from step8 import cap
from step9 import write_csv, stats, text_pose
from statics import require
from workspace import hip_caps
from workspace import estimates, read_limits, JOINTS


def read_route(path):
    names=['cycle','vx_mm_s','vy_mm_s','yaw_deg_s']
    with open(path,encoding='utf-8-sig',newline='') as f:
        rows=csv.reader(f)
        require(next(rows,None)==names,'Expected '+','.join(names))
        out=[]
        for line,data in enumerate(rows,2):
            require(len(data)==4,'Expected four entries in row '+str(line))
            r,x,y,w=map(float,data)
            out.append((r,x,y,radians(w)))
    return out


def pad_axes(device,channels,centers=None):
    """Read only ABS axes. absinfo also provides the current value on old evdev."""
    values=[]
    old=None
    if not hasattr(device,'absinfo'):
        # EV_ABS = 3. Older Jetson python-evdev exposes the same axis tuples here.
        old=dict(device.capabilities(absinfo=True).get(3,()))
    for i,channel in enumerate(channels):
        info=device.absinfo(channel) if old is None else old.get(channel)
        require(info is not None,'Missing analog axis, verify the input node and turn axis')
        center=(info.min+info.max)/2. if centers is None else centers[i]
        values.append(axis(info.value,info.min,center,info.max))
    return tuple(values)


def monitor(args):
    """Show a body-command preview only. No I2C, PWM or actuator code."""
    try:
        from evdev import InputDevice, ecodes
    except ImportError:
        raise ValueError('Only --monitor-pad needs python-evdev on Linux. --sticks works offline.')
    codes=[ecodes.ABS_X,ecodes.ABS_Y,getattr(ecodes,args.turn_axis)]
    device=InputDevice(args.monitor_pad)
    try:
        print('Read only. {} on {}. Turn via {}. Ctrl+C to end.'.format(
            device.name,args.monitor_pad,args.turn_axis))
        print('AXES right/down/right | request X Y yaw deg/s | body X Y yaw deg/s')
        if args.frame=='world':
            print('Uses the fixed heading argument for the preview. No IMU input.')
        while True:
            raw=pad_axes(device,codes,args.centers)
            cmd=sticks(*raw,args.max_speed,radians(args.max_turn),args.dead)
            body=in_body(cmd,args.frame,radians(args.heading))
            print('{:+.3f} {:+.3f} {:+.3f}  {}  {}'.format(*raw,text_pose(cmd),text_pose(body)),flush=True)
            time.sleep(.1)
    except KeyboardInterrupt:
        return 0
    finally:
        device.close()


def show(d):
    p=d.plan
    print('Step 10  |  {}  |  {}-relative translation  |  offline'.format(p.timing.gait,d.path.frame))
    print('Initial yaw {:.5g} deg   period {:.6g} -> {:.6g} s    velocity multiplier {:.6f}'.format(
        degrees(d.path.heading),p.requested,p.period,d.scale))
    if isinstance(d.path,Constant):
        print('Requested cruise (mm/s, mm/s, deg/s) '+text_pose(d.path.command))
        print('Planned cruise   (mm/s, mm/s, deg/s) '+text_pose(d.command))
        print('Equivalent cruise in B at initial heading '+text_pose(
            in_body(d.command,d.path.frame,d.path.heading)))
        if d.path.frame=='body':
            c=center(d.command)
            if c is not None:
                print('Turn center in B ({:.4f}, {:.4f}) mm    radius {:.4f} mm'.format(
                    c[0],c[1],hypot(*c)))
        if not d.path.moving:
            print('Zero command. All feet remain planted.')
        elif p.from_rest:
            print('One acceleration cycle, {} cruise cycle(s), one braking cycle.'.format(p.cycles))
        else:
            print('Steady command window. The robot is already moving at t=0.')
            if not d.path.repeating:
                print('World translation with yaw. Do not loop these joint samples.')
    else:
        print('Smooth route with {} keyframes. Includes start and stop.'.format(len(d.path.times)))
    if p.limiter:
        print('Sampled period floor {:.7g} s from {} {} {} at cycle {:.5g}'.format(p.bound,*p.limiter))
    end=p.frames[-1]
    print('Final (world X mm, Y mm, heading deg) {} at {:.6g} s'.format(text_pose(end.body.p),end.t))
    print('Foot travel in W between successive anchors (mm)')
    print('leg   lift s    land s       dX        dY    distance')
    for row in landings(d):
        print('{:4} {:8.3f} {:8.3f} {:9.3f} {:9.3f} {:10.3f}'.format(*row))
    r,st,peak,share=stats(p)
    print('COM from component model.' if p.uses_mass_model else
          'Assumed COM in B (mm) ({:.5g}, {:.5g})'.format(*st['projected_com_mm']))
    print('Minimum static margin {:.4f} mm at {:.6g} s, edge {}'.format(
        st['margin_mm'],r*p.period,'-'.join(st['limiting_edge'])))
    if share:
        print('Peak static share {:.3%} on {} at {:.6g} s'.format(share[0],share[1],share[2]*p.period))
    print('Peak joint speed {:.4f} deg/s on {} {} at {:.6g} s'.format(*peak[:3],peak[3]*p.period))
    print('Minimum singular value {:.4f} mm/rad'.format(
        min(z.sigma_min for f in p.frames for z in f.legs.values())))
    print('Joint   min deg    max deg   peak deg/s   peak deg/s^2')
    for i,j in enumerate(JOINTS):
        joints=[leg.joints for f in p.frames for leg in f.legs.values()]
        q=[x.p[i] for x in joints]
        print('  {} {:11.3f} {:10.3f} {:12.3f} {:14.3f}'.format(
            j,degrees(min(q)),degrees(max(q)),degrees(max(abs(m.v[i]) for m in joints)),
            degrees(max(abs(m.a[i]) for m in joints))))
    for r,why in p.issues:
        print('FLAG at {:.6g} s   {}'.format(r*p.period,why))
    if not p.issues:
        print('No sampled violation of enabled checks.')
    if p.unknown:
        print('Unknown inputs')
        for msg in p.unknown:
            print('  '+msg)
    print('Projected inter-leg check. No sensor correction, dynamic forces, contact detection or slip model. No servo commands.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    src=parser.add_mutually_exclusive_group()
    src.add_argument('--test',action='store_true',help='Run all offline tests')
    src.add_argument('--velocity',nargs=3,type=float,metavar=('VX','VY','YAW_DEG_S'),
                     help='Command in mm/s, mm/s, degrees/s. No input means stand still.')
    src.add_argument('--sticks',nargs=3,type=float,metavar=('LX','LY','RX'),
                     help='Normalized axes in [-1,1]. Right and down positive.')
    src.add_argument('--route',metavar='CSV',help='cycle,vx_mm_s,vy_mm_s,yaw_deg_s')
    src.add_argument('--monitor-pad',metavar='DEVICE',help='Read-only evdev stick and command preview')
    parser.add_argument('--frame',choices=['body','world'],default='body')
    parser.add_argument('--heading',type=float,default=0.,metavar='DEG',help='Initial CCW yaw')
    parser.add_argument('--dead',type=float,default=.12,help='Stick dead zone')
    parser.add_argument('--max-speed',type=float,default=5.,metavar='MM_S',help='Stick scale, demo only')
    parser.add_argument('--max-turn',type=float,default=1.,metavar='DEG_S',help='Stick yaw scale, demo only')
    parser.add_argument('--centers',type=float,nargs=3,help='Raw stick centers for --monitor-pad')
    parser.add_argument('--turn-axis',choices=['ABS_RX','ABS_Z','ABS_RY','ABS_RZ'],default='ABS_RX')
    parser.add_argument('--gait',choices=['wave','ripple','tripod'],default='ripple')
    parser.add_argument('--period',type=float,default=6.,metavar='S')
    parser.add_argument('--cycles',type=int,default=1,help='Cruise cycles')
    parser.add_argument('--from-rest',action='store_true',help='Add one start and one stop cycle')
    parser.add_argument('--lift',type=float,default=20.,metavar='MM')
    parser.add_argument('--duty',type=float)
    parser.add_argument('--slices',type=int,default=80,help='Even number of intervals per swing')
    data=parser.add_mutually_exclusive_group()
    data.add_argument('--model',metavar='JSON',help='Step 7.5 model')
    data.add_argument('--com-xy',type=float,nargs=2,metavar=('X','Y'),help='Assumed COM projection in B mm')
    bounds=parser.add_mutually_exclusive_group()
    bounds.add_argument('--estimates',action='store_true',help='Provisional k and a travel')
    bounds.add_argument('--limits',metavar='CSV',help='Step 6 joint travel')
    parser.add_argument('--speed',type=cap,nargs=3,metavar=('H','K','A'),help='Joint caps deg/s or none')
    parser.add_argument('--accel',type=cap,nargs=3,metavar=('H','K','A'),help='Joint caps deg/s^2 or none')
    parser.add_argument('--min-margin',type=float,metavar='MM')
    parser.add_argument('--min-sigma',type=float,metavar='MM_PER_RAD')
    parser.add_argument('--min-x',type=float,metavar='MM')
    parser.add_argument('--ankle-margin',type=float,metavar='DEG')
    parser.add_argument('--csv',metavar='FILE',help='Export checked samples to a new path')
    args=parser.parse_args()
    if args.test:
        from test_step7 import run_tests
        from test_statics import run as static
        from test_trajectory import run as swing
        from test_gait import run as gait
        from test_direction import run
        run_tests()
        static()
        swing()
        gait()
        run()
        return 0
    try:
        if args.monitor_pad:
            require(not args.csv,'--monitor-pad only prints input values')
            return monitor(args)
        require(args.centers is None,'--centers applies to --monitor-pad')
        command=None
        if args.sticks is not None:
            command=sticks(*args.sticks,args.max_speed,radians(args.max_turn),args.dead)
        if args.velocity is not None:
            x,y,w=args.velocity
            command=x,y,radians(w)
        if args.estimates:
            print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
        bounds=hip_caps(read_limits(args.limits) if args.limits else estimates() if args.estimates else {})
        result=plan(command,period=args.period,cycles=args.cycles,from_rest=args.from_rest,
                    frame=args.frame,heading=radians(args.heading),gait=args.gait,duty=args.duty,
                    lift=args.lift,slices=args.slices,limits=bounds,com_xy=args.com_xy,
                    model=read_json(args.model) if args.model else None,speeds=args.speed,
                    accelerations=args.accel,min_sigma=args.min_sigma,min_x=args.min_x,
                    min_margin=args.min_margin,
                    ankle_margin=None if args.ankle_margin is None else radians(args.ankle_margin),
                    route=read_route(args.route) if args.route is not None else None)
        show(result)
        if result.plan.issues:
            if args.csv:
                print('Withheld CSV for a flagged plan.')
            return 1
        if args.csv:
            write_csv(result.plan,args.csv)
            print('Wrote '+args.csv)
        return 0
    except (OSError,TypeError,ValueError,ArithmeticError,AttributeError,csv.Error) as exc:
        parser.error(str(exc))


if __name__=='__main__':
    raise SystemExit(main())
