"""Single swing on level ground, plus time-resolved checks of all six legs.

Defaults are a mathematical example using the right middle leg. No hardware I/O.
CLI inputs are mm, degrees and seconds. Use --estimates to opt into provisional
shared knee and ankle travel. Use --model for component masses and torque data.
"""
import argparse
import csv
from math import degrees, radians
from leg_frames import LEGS
from trajectory import plan
from stance import read_json
from workspace import hip_caps
from workspace import JOINTS, estimates, read_limits


def print3(v, angle=False):
    values = [degrees(x) if angle else x for x in v]
    return ' '.join('{:9.3f}'.format(0. if abs(x)<5e-7 else x) for x in values)


def report(p):
    f=p.frames
    leg=p.leg
    print('Offline single swing | '+leg+' | frame W starts aligned with the chassis')
    print('Step in W [mm]  '+print3(p.delta)+'   lift {:.4g} mm'.format(p.height))
    print('Body travel [mm, mm, deg] '+print3(p.body_delta[:2]+(degrees(p.body_delta[2]),)))
    print('Requested {:.6g} s   planned {:.6g} s   {} samples'.format(
        p.requested,p.duration,len(f)))
    if p.limiter:
        name,j,kind,u=p.limiter
        print('Sampled time bound {:.7g} s from {} {} {} at u={:.5f}'.format(
            p.time_floor,name,j,kind,u))
    if p.duration>p.requested:
        print('Applied one slower clock to all joint and Cartesian targets.')
    if p.uses_mass_model:
        print('Moving COM from entered component data. Holding torques are quasi-static.')
    else:
        print('Fixed assumed COM in body axes [mm] '+print3(f[0].statics['projected_com_mm']))
    print('Swing samples in fixed mount L [mm], followed by joint angles [deg]')
    print('   u      t(s)       X_L       Y_L       Z_L         h         k         a')
    for r in (f[0],f[len(f)//2],f[-1]):
        s=r.legs[leg]
        print('{:5.2f} {:8.4f}  {} {}'.format(r.u,r.t,print3(s.mount.p),print3(s.joints.p,True)))
    print('Sampled ranges for '+leg+' [deg]   peak magnitudes [deg/s, deg/s^2]')
    for j,joint in enumerate(JOINTS):
        def value(row):
            x=row.legs[leg].joints.p[j]
            return 0. if abs(x)<1.e-13 else x
        lo=min(f,key=value)
        hi=max(f,key=value)
        v=max(abs(row.legs[leg].joints.v[j]) for row in f)
        a=max(abs(row.legs[leg].joints.a[j]) for row in f)
        print('  {}  {:+8.3f} at u={:.4f} to {:+8.3f} at u={:.4f}   {:9.3f}   {:9.3f}'.format(
            joint,degrees(value(lo)),lo.u,degrees(value(hi)),hi.u,degrees(v),degrees(a)))
    worst=min((s.sigma_min,i,r.u) for r in f for i,s in r.legs.items())
    print('All legs, lowest singular value {:.4f} mm/rad at {} u={:.4f}'.format(*worst))
    margins=[p.transfers[k]['margin_mm'] for k in ('before','after')]
    print('Support margin [mm]   before {:.3f}   worst in swing {:.3f}   after {:.3f}'.format(
        margins[0],min(r.statics['margin_mm'] for r in f),margins[1]))
    if p.uses_mass_model:
        reports=[r.statics for r in f]+list(p.transfers.values())
        if all(d['hold_Nm'] is not None for d in reports):
            peaks=[max(abs(d['hold_Nm'][l][j]) for l in LEGS for d in reports) for j in range(3)]
            print('Largest absolute static holding torques over six legs [N m] h k a '+print3(peaks))
    for u,msg in p.issues:
        print('FLAG at u={:.5f}, t={:.6g} s   {}'.format(u,u*p.duration,msg))
    if not p.issues:
        print('No sampled violation of the enabled checks.')
    if p.unknown:
        print('Unverified inputs')
        for message in p.unknown:
            print('  '+message)
    print('Five planted feet in swing. Projected inter-leg check. No contact impact, inertial torque or slip model.')
    print('Discrete offline checks only. No commands sent.')


def columns(prefix,names,unit):
    return [prefix+axis+'_'+unit for axis in names]


def write_csv(p,path):
    """Diagnostic long-form CSV. Fail closed for identified violations or existing files."""
    if p.issues:
        raise ValueError('A failed trajectory cannot be exported')
    header=['t_s','u','leg','role']
    for frame in ('W','L'):
        for prefix,unit in (('p','mm'),('v','mm_s'),('a','mm_s2')):
            header+=columns(prefix+'_'+frame+'_','XYZ',unit)
    for prefix,unit in (('','deg'),('d','deg_s'),('dd','deg_s2')):
        header+=columns(prefix,JOINTS,unit)
    header+=['x_EE_mm','sigma_min_mm_rad','COM_B_X_mm','COM_B_Y_mm','margin_mm',
             'weight_share','Fz_N']+columns('static_',JOINTS,'Nm')
    with open(path,'x',encoding='utf-8',newline='') as out:
        writer=csv.writer(out)
        writer.writerow(header)
        for frame in p.frames:
            stat=frame.statics
            for leg in LEGS:
                z=frame.legs[leg]
                row=[frame.t,frame.u,leg,'swing' if leg==p.leg else 'support']
                for motion in (z.world,z.mount):
                    for triple in motion:
                        row.extend(triple)
                for triple in z.joints:
                    row.extend(map(degrees,triple))
                row.extend([z.x_ee,z.sigma_min,*stat['projected_com_mm'],stat['margin_mm'],
                            stat['shares'].get(leg,0.),
                            stat['forces_B_N'].get(leg,(0.,0.,0.))[2] if stat['forces_B_N'] else None])
                row.extend(stat['hold_Nm'][leg] if stat['hold_Nm'] else [None]*3)
                writer.writerow(row)


def cap(x):
    if x.lower() in ('none','?'):
        return None
    return radians(float(x))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--test',action='store_true',help='Run tests including earlier steps')
    parser.add_argument('--leg',choices=LEGS,default='RM')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--outward',type=float,metavar='MM',help='Along initial hip +x. Default 30 mm')
    mode.add_argument('--move',type=float,nargs=2,metavar=('DX','DY'),help='Displacement of swing foot in W')
    parser.add_argument('--lift',type=float,default=20.,metavar='MM')
    parser.add_argument('--duration',type=float,default=1.,metavar='SECONDS')
    parser.add_argument('--samples',type=int,default=401,help='Initial time grid. Add midpoint if missing')
    parser.add_argument('--body',type=float,nargs=3,default=(0.,0.,0.),metavar=('DX','DY','YAW_DEG'),
                        help='Optional smooth body displacement in W over the same swing')
    data=parser.add_mutually_exclusive_group()
    data.add_argument('--model',metavar='JSON',help='Completed mass and pose model from Step 7.5')
    data.add_argument('--com-xy',type=float,nargs=2,metavar=('X','Y'),help='Fixed COM in B without a model')
    limits=parser.add_mutually_exclusive_group()
    limits.add_argument('--estimates',action='store_true',help='Provisional knee and ankle travel')
    limits.add_argument('--limits',metavar='CSV',help='Step 6 position bounds')
    parser.add_argument('--speed',nargs=3,type=cap,metavar=('H','K','A'),help='deg/s or none per joint')
    parser.add_argument('--accel',nargs=3,type=cap,metavar=('H','K','A'),help='deg/s^2 or none per joint')
    parser.add_argument('--min-sigma',type=float,metavar='MM_PER_RAD')
    parser.add_argument('--min-x',type=float,metavar='MM',help='Minimum projected x_EE')
    parser.add_argument('--ankle-margin',type=float,metavar='DEG',help='Minimum distance from ±90 degrees')
    parser.add_argument('--min-margin',type=float,metavar='MM',help='Minimum support margin')
    parser.add_argument('--csv',metavar='FILE',help='New diagnostic CSV. Unknown fields are blank')
    args=parser.parse_args()
    if args.test:
        from test_step7 import run_tests
        from test_statics import run as static_checks
        from test_trajectory import run
        run_tests()
        static_checks()
        run()
        return 0
    try:
        bounds=hip_caps(read_limits(args.limits) if args.limits else estimates() if args.estimates else {})
        if args.estimates:
            print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
        p=plan(leg=args.leg,move=args.move,outward=args.outward,height=args.lift,
               duration=args.duration,samples=args.samples,
               body_delta=(args.body[0],args.body[1],radians(args.body[2])),
               model=read_json(args.model) if args.model else None, com_xy=args.com_xy,
               limits=bounds,speeds=args.speed,accelerations=args.accel,
               min_sigma=args.min_sigma,min_x=args.min_x,
               ankle_margin=None if args.ankle_margin is None else radians(args.ankle_margin),
               min_margin=args.min_margin)
        report(p)
        if p.issues:
            if args.csv:
                print('Withheld CSV because of the flagged trajectory.')
            return 1
        if args.csv:
            write_csv(p,args.csv)
            print('Wrote '+args.csv)
        return 0
    except (ValueError,OSError,ArithmeticError,csv.Error,TypeError) as exc:
        parser.error(str(exc))


if __name__=='__main__':
    raise SystemExit(main())
