"""Full Step 10 planner for the spider. Units on the command line are degrees,
mm and seconds. No IMU, PWM or servo I/O. The floor is at neutral foot height."""
import argparse
import csv
from math import radians,degrees
from rigid import angles
from spatial import plan6,TwistPath
from step10 import read_route
from direction import sticks
from stance import read_json
from workspace import hip_caps
from workspace import read_limits,estimates,JOINTS
from step8 import cap,columns
from step9 import stats
from statics import require,ZERO
from leg_frames import LEGS


def write_csv6(d,path):
    p=d.plan
    require(not p.issues,'Flagged plans cannot be exported')
    names=['time_s','cycle','leg','contact']
    names+=columns('origin_W_','XYZ','mm')+['roll_deg','pitch_deg','yaw_deg']
    names+=['R_WB_{}{}'.format(i,j) for i in 'xyz' for j in 'xyz']
    for item,frame,unit in [('omega','B','rad_s'),('v','B','mm_s'),('alpha','B','rad_s2'),
                            ('v','W','mm_s'),('a','W','mm_s2')]:
        names+=columns(item+'_'+frame+'_','XYZ',unit)
    for space in ('W','L'):
        for key,unit in (('p','mm'),('v','mm_s'),('a','mm_s2')):
            names+=columns('foot_'+key+'_'+space+'_','XYZ',unit)
    for key,unit in (('','deg'),('d','deg_s'),('dd','deg_s2')):
        names+=columns(key,JOINTS,unit)
    names+=['x_EE_mm','sigma_min_mm_rad','margin_mm','prior_margin_mm',
            'weight_share','Fz_W_N']+columns('hold_',JOINTS,'Nm')
    boundaries={r:q['margin_mm'] for r,q in p.boundary}
    with open(path,'x',encoding='utf-8',newline='') as fp:
        out=csv.writer(fp)
        out.writerow(names)
        for f in p.frames:
            b=f.body
            st=f.statics
            body=list(b.p)+list(map(degrees,angles(b.R)))
            body.extend(e for row in b.R for e in row)
            body.extend(b.twist+b.alpha+b.v+b.a)
            for l in LEGS:
                z=f.legs[l]
                row=[f.t,f.u,l,'stance' if l in st['support'] else 'swing']+body
                for state in (z.world,z.mount):
                    for value in state:
                        row.extend(value)
                for q in z.joints:
                    row.extend(map(degrees,q))
                row.extend([z.x_ee,z.sigma_min,st['margin_mm'],boundaries.get(f.u),
                            st['shares'].get(l,0.),st['forces_W_N'].get(l,ZERO)[2]
                            if st.get('forces_W_N') else None])
                row.extend(st['hold_Nm'][l] if st['hold_Nm'] else [None]*3)
                out.writerow(row)


def pretty(xs):
    return '  '.join('{:+.5f}'.format(x) for x in xs)


def show(d):
    path,p=d.path,d.plan
    mode='held twist' if isinstance(path,TwistPath) and path.frame=='body' else (
         'world angular and origin velocities' if isinstance(path,TwistPath) else
         ('heading' if path.frame=='body' else 'world')+' drive with posture targets')
    print('Step 10 | SE(3) | {} | {}'.format(mode,p.timing.gait if path.moving else 'planted'))
    print('Period {:.6g} -> {:.6g} s, speed factor {:.6g}'.format(p.requested,p.period,d.scale))
    if p.limiter:
        print('Sampled period floor {:.7g} s from {} {} {} at cycle {:.5g}'.format(p.bound,*p.limiter))
    if d.command:
        if isinstance(path,TwistPath):
            print('Cruise angular (deg/s), translation (mm/s), {} axes'.format(path.frame))
            print(pretty(tuple(map(degrees,d.command[:3]))+d.command[3:]))
        else:
            print('Cruise X Y (mm/s), yaw (deg/s)  '+pretty(d.command[:2]+(degrees(d.command[2]),)))
    b=p.frames[-1].body
    print('Final time (s)                     {:.5f}'.format(p.frames[-1].t))
    print('Final origin W (mm)                '+pretty(b.p))
    print('Final roll, pitch and yaw (deg)    '+pretty(map(degrees,angles(b.R))))
    print('Final joint angles in degrees')
    print('Leg       h          k          a')
    for l in LEGS:
        print(l+'    '+pretty(map(degrees,p.frames[-1].legs[l].joints.p)))
    r,q,peak,_=stats(p)
    print('Minimum static margin {:.5f} mm at {:.5g} s'.format(q['margin_mm'],r*p.period))
    print('Peak joint speed {:.5f} deg/s on {} {} at {:.5g} s'.format(*peak[:3],peak[3]*p.period))
    print('Component mass model' if p.uses_mass_model else 'Assumed fixed COM at body origin')
    if p.issues:
        for t,why in p.issues:
            print('FLAG at {:.6g} s   {}'.format(t*p.period,why))
    else:
        print('Enabled sampled checks passed.')
    if p.unknown:
        print('Unspecified inputs')
        for item in p.unknown:
            print('  '+item)
    print('Flat ground. Projected inter-leg check. No dynamics, slip, IMU or hardware checks.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    src=p.add_mutually_exclusive_group()
    src.add_argument('--twist',nargs=6,type=float,metavar=('WX','WY','WZ','VX','VY','VZ'),
                     help='Hold angular and origin velocities along body or world axes')
    src.add_argument('--velocity',nargs=3,type=float,metavar=('VX','VY','YAW_RATE'),
                     help='Drive in the horizontal plane, with optional --posture')
    src.add_argument('--sticks',nargs=3,type=float,metavar=('LX','LY','RX'))
    src.add_argument('--route',help='Step 10 route CSV, with optional --posture')
    src.add_argument('--test',action='store_true',help='Offline tests including the previous planner')
    p.add_argument('--posture',nargs=3,type=float,metavar=('ROLL','PITCH','RISE_MM'),
                   help='Tilt in degrees and height change in mm, reached over one period')
    p.add_argument('--plant',action='store_true',help='Keep all feet fixed even for translation and yaw')
    p.add_argument('--frame',choices=('body','world'),default='body',
                   help='With --velocity, body means level heading. With --twist it means full body axes.')
    p.add_argument('--heading',type=float,default=0.,metavar='DEG')
    p.add_argument('--period',type=float,default=6.,metavar='S')
    p.add_argument('--cycles',type=int,default=1)
    p.add_argument('--from-rest',action='store_true',help='Add a start cycle and a stop cycle')
    p.add_argument('--gait',choices=('ripple','wave','tripod'),default='ripple')
    p.add_argument('--lift',type=float,default=20.,metavar='MM')
    p.add_argument('--duty',type=float)
    p.add_argument('--slices',type=int,default=80)
    p.add_argument('--max-speed',type=float,default=5.,help='Demo stick scale, mm/s')
    p.add_argument('--max-turn',type=float,default=1.,help='Demo stick scale, deg/s')
    p.add_argument('--dead',type=float,default=.12)
    p.add_argument('--model',help='Completed Step 7.5 component JSON')
    lim=p.add_mutually_exclusive_group()
    lim.add_argument('--estimates',action='store_true',help='Provisional knee and ankle travel bounds')
    lim.add_argument('--limits',help='Step 6 CSV')
    for key in ('speed','accel'):
        p.add_argument('--'+key,type=cap,nargs=3,metavar=('H','K','A'),
                       help='Positive caps in deg/s or deg/s^2. Use none where unknown.')
    p.add_argument('--min-margin',type=float)
    p.add_argument('--min-sigma',type=float)
    p.add_argument('--min-x',type=float)
    p.add_argument('--ankle-margin',type=float)
    p.add_argument('--csv',help='New file for checked samples')
    a=p.parse_args()
    if a.test:
        from test_spatial import run_all
        run_all()
        return 0
    try:
        require(a.twist is None or a.posture is None,'Use --posture with the planar driver or alone')
        twist=None if a.twist is None else tuple(map(radians,a.twist[:3]))+tuple(a.twist[3:])
        posture=ZERO if a.posture is None else tuple(map(radians,a.posture[:2]))+(a.posture[2],)
        vel=None
        if a.sticks:
            vel=sticks(*a.sticks,a.max_speed,radians(a.max_turn),a.dead)
        elif a.velocity:
            x,y,w=a.velocity
            vel=x,y,radians(w)
        limits=hip_caps(read_limits(a.limits) if a.limits else estimates() if a.estimates else {})
        if a.estimates:
            print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
        d=plan6(twist=twist,velocity=vel,posture=posture,plant=a.plant,cycles=a.cycles,
                period=a.period,heading=radians(a.heading),frame=a.frame,gait=a.gait,
                from_rest=a.from_rest,duty=a.duty,lift=a.lift,slices=a.slices,
                speeds=a.speed,accelerations=a.accel,limits=limits,min_margin=a.min_margin,
                min_sigma=a.min_sigma,min_x=a.min_x,
                ankle_margin=None if a.ankle_margin is None else radians(a.ankle_margin),
                model=read_json(a.model) if a.model else None,route=read_route(a.route) if a.route else None)
        show(d)
        if d.plan.issues:
            return 1
        if a.csv:
            write_csv6(d,a.csv)
            print('Wrote '+a.csv)
        return 0
    except (TypeError,ValueError,ArithmeticError,OSError,csv.Error) as exc:
        p.error(str(exc))


if __name__=='__main__':
    raise SystemExit(main())
