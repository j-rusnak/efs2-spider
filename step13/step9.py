"""Step 9. Plan and check complete six-leg gait cycles. Offline only, no servo commands."""
import argparse
import csv
from math import degrees, radians
from gait import GROUPS, reports, cycle
from leg_frames import LEGS
from stance import read_json
from step8 import cap, columns
from workspace import hip_caps
from workspace import JOINTS, estimates, read_limits


def stats(p):
    r,critical = min(reports(p),key=lambda pair:pair[1]['margin_mm'])
    z = [(leg,f.u,s) for f in p.frames for leg,s in f.legs.items()]
    v,l,j,u = max((degrees(abs(s.joints.v[i])),l,j,u)
                  for l,u,s in z for i,j in enumerate(JOINTS))
    high = max((share,l,u) for u,rep in reports(p) if rep['shares']
               for l,share in rep['shares'].items()) if all(rep['shares'] for _,rep in reports(p)) else None
    return r,critical,(v,l,j,u),high


def write_csv(p,path):
    """One row per foot and instant. Store the right-hand state at contact events."""
    if p.issues:
        raise ValueError('Flagged plans cannot be exported')
    header = ['t_s','cycle_count','leg','local_phase','swing_u','role',
              'body_X_mm','body_Y_mm','body_yaw_deg','body_vx_W_mm_s','body_vy_W_mm_s','yaw_deg_s']
    for tag in ('W','L'):
        for prefix,unit in (('p','mm'),('v','mm_s'),('a','mm_s2')):
            header+=columns(prefix+'_'+tag+'_','XYZ',unit)
    for prefix,unit in (('','deg'),('d','deg_s'),('dd','deg_s2')):
        header+=columns(prefix,JOINTS,unit)
    header+=['x_EE_mm','sigma_min_mm_rad','COM_B_X_mm','COM_B_Y_mm','margin_mm',
             'prior_margin_mm','weight_share','Fz_N']+columns('static_',JOINTS,'Nm')
    from gait import clock
    boundaries = {r:d['margin_mm'] for r,d in p.boundary}
    with open(path,'x',encoding='utf-8',newline='') as file:
        w = csv.writer(file)
        w.writerow(header)
        for f in p.frames:
            st = f.statics
            for l in LEGS:
                z = f.legs[l]
                _,phase,u = clock(f.u,p.timing.offset[l],p.timing.width)
                support = l in st['support']
                row = [f.t,f.u,l,phase,None if support else u,'stance' if support else 'swing']
                for b in (f.body.p,f.body.v):
                    row.extend((b[0],b[1],degrees(b[2])))
                for motion in (z.world,z.mount):
                    for xyz in motion:
                        row.extend(xyz)
                for q in z.joints:
                    row.extend(map(degrees,q))
                row.extend((z.x_ee,z.sigma_min,*st['projected_com_mm'],st['margin_mm'],
                            boundaries.get(f.u),st['shares'].get(l,0.),
                            st['forces_B_N'].get(l,(0.,0.,0.))[2] if st['forces_B_N'] else None))
                row.extend(st['hold_Nm'][l] if st['hold_Nm'] else [None]*3)
                w.writerow(row)


def text_pose(v):
    return '({:.4f}, {:.4f}, {:.4f})'.format(v[0],v[1],degrees(v[2]))


def report(p):
    t = p.timing
    print('Spider Robot  |  Step 9  |  '+t.gait)
    print('Per cruise cycle, integrated body-frame input (mm, mm, deg) '+text_pose(p.stride))
    print('Duty {:.8f}   requested {:.6g} s   planned {:.6g} s   lift {:.4g} mm'.format(
        t.beta,p.requested,p.period,p.lift))
    print('Cruise velocity (body mm/s, mm/s, deg/s) '+text_pose(tuple(x/p.period for x in p.stride)))
    if any(p.stride):
        print('Swing {:.6g} s   stance {:.6g} s   all-six interval {:.6g} s per slot'.format(
            p.period*t.width,p.period*t.beta,p.period*t.gap))
        if t.gap==0:
            print('No time for load handoff. Both one-sided contact sets are screened.')
        print('Swing groups      lift (s)    apex (s)   touch (s) in a cycle')
        for group in t.groups:
            a = t.offset[group[0]]
            print('{:14} {:10.5f}  {:10.5f}  {:10.5f}'.format(
                ' '.join(group), a*p.period, (a+t.width/2)*p.period, (a+t.width)*p.period))
        print('Start and stop ramps included.' if p.from_rest else
              'Periodic steady gait. The first sample is already in motion.')
    else:
        print('Zero command. All six feet stay planted.')
    print('{} instants over {:.6g} s   final world pose (mm, mm, deg) {}'.format(
          len(p.frames),p.frames[-1].t,text_pose(p.frames[-1].body.p)))
    if p.limiter:
        print('Sampled period floor {:.7g} s from {} {} {} at cycle {:.6f}'.format(
            p.bound,*p.limiter))
    r,critical,peak,high = stats(p)
    if p.uses_mass_model:
        print('Moving COM from the supplied component model. Vertical loads and holding torque are quasi-static.')
    else:
        print('Fixed assumed COM in body (mm) ({:.4g}, {:.4g})'.format(*critical['projected_com_mm']))
    print('Minimum support margin {:.5f} mm at {:.6g} s along {} with {} supporting'.format(
        critical['margin_mm'],r*p.period,'-'.join(critical['limiting_edge']),' '.join(critical['support'])))
    if high:
        print('Peak single-foot load share {:.3%} on {} at {:.6g} s'.format(high[0],high[1],high[2]*p.period))
    print('Peak joint speed {:.4f} deg/s on {} {} at {:.6g} s'.format(*peak[:3],peak[3]*p.period))
    print('All legs   min deg   max deg    peak deg/s    peak deg/s^2')
    for i,j in enumerate(JOINTS):
        allq = [leg.joints for f in p.frames for leg in f.legs.values()]
        q = [x.p[i] for x in allq]
        print('  {:3} {:11.3f} {:9.3f} {:12.3f} {:15.3f}'.format(
            j,degrees(min(q)),degrees(max(q)),degrees(max(abs(m.v[i]) for m in allq)),
            degrees(max(abs(m.a[i]) for m in allq))))
    print('Minimum singular value {:.4f} mm/rad'.format(
        min(z.sigma_min for f in p.frames for z in f.legs.values())))
    if p.uses_mass_model and all(rep['hold_Nm'] for _,rep in reports(p)):
        torque = [max(abs(d['hold_Nm'][l][j]) for _,d in reports(p) for l in LEGS) for j in range(3)]
        print('Peak |static holding torque| (N m) h {:.5g}  k {:.5g}  a {:.5g}'.format(*torque))
    for r,msg in p.issues:
        print('FLAG at {:.6g} s   {}'.format(r*p.period,msg))
    if not p.issues:
        print('No sampled violation of the enabled checks.')
    if p.unknown:
        print('Unknown inputs')
        for item in p.unknown:
            print('  '+item)
    print('Offline only. Projected inter-leg check. No servo commands, dynamic loads, ground sensing or slip model.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--test',action='store_true',help='Run tests including all earlier steps')
    parser.add_argument('--gait',choices=['wave','ripple','tripod','all'],default='wave')
    parser.add_argument('--stride',nargs=2,type=float,metavar=('DX','DY'),default=[30.,0.],
                        help='Per-cycle body input in mm, +X forward and +Y left')
    parser.add_argument('--turn',type=float,default=0.,metavar='DEG',help='Yaw per cycle, positive left')
    parser.add_argument('--period',type=float,default=6.,metavar='S',help='Requested full cycle time')
    parser.add_argument('--lift',type=float,default=20.,metavar='MM')
    parser.add_argument('--duty',type=float,help='Stance fraction. Default reserves 10 percent of each slot for handoff')
    parser.add_argument('--cycles',type=int,default=1,help='Cruise cycles')
    parser.add_argument('--from-rest',action='store_true',help='Include startup and stop, one extra cycle each')
    parser.add_argument('--slices',type=int,default=80,help='Even number of intervals per swing, at least 8')
    data=parser.add_mutually_exclusive_group()
    data.add_argument('--model',metavar='JSON',help='Step 7.5 component and geometry file')
    data.add_argument('--com-xy',nargs=2,type=float,metavar=('X','Y'),help='Assumed body-frame COM in mm')
    bounds=parser.add_mutually_exclusive_group()
    bounds.add_argument('--limits',metavar='CSV',help='Step 6 position limits')
    bounds.add_argument('--estimates',action='store_true',help='Use provisional knee and ankle bounds')
    parser.add_argument('--speed',nargs=3,type=cap,metavar=('H','K','A'),help='deg/s or none per joint')
    parser.add_argument('--accel',nargs=3,type=cap,metavar=('H','K','A'),help='deg/s^2 or none per joint')
    parser.add_argument('--min-sigma',type=float,metavar='MM_PER_RAD')
    parser.add_argument('--min-x',type=float,metavar='MM',help='Minimum outward x_EE')
    parser.add_argument('--ankle-margin',type=float,metavar='DEG',help='Clearance from folded and straight poses')
    parser.add_argument('--min-margin',type=float,metavar='MM',help='Minimum support margin')
    parser.add_argument('--csv',metavar='FILE',help='Create one diagnostics file if no enabled check fails')
    args=parser.parse_args()
    if args.test:
        from test_step7 import run_tests
        from test_statics import run as run_static
        from test_trajectory import run as run_swing
        from test_gait import run
        run_tests()
        run_static()
        run_swing()
        run()
        return 0
    if args.gait=='all' and args.csv:
        parser.error('Choose a single gait for CSV export')
    try:
        model = read_json(args.model) if args.model else None
        limits=hip_caps(read_limits(args.limits) if args.limits else estimates() if args.estimates else {})
        if args.estimates:
            print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
        flagged=False
        for name in (('wave','ripple','tripod') if args.gait=='all' else [args.gait]):
            p=cycle(name,args.stride,radians(args.turn),args.period,args.lift,args.duty,
                    args.cycles,args.from_rest,args.slices,model,args.com_xy,limits,
                    args.speed,args.accel,args.min_sigma,args.min_x,
                    None if args.ankle_margin is None else radians(args.ankle_margin),args.min_margin)
            report(p)
            if p.issues:
                flagged=True
                if args.csv:
                    print('Withheld CSV for a flagged plan.')
            elif args.csv:
                write_csv(p,args.csv)
                print('Wrote '+args.csv)
            print()
        return int(flagged)
    except (OSError,TypeError,ValueError,ArithmeticError,csv.Error) as err:
        parser.error(str(err))


if __name__=='__main__':
    raise SystemExit(main())
