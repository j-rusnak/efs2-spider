#!/usr/bin/env python3
"""Step 7 | Instantaneous leg velocities, singularities and external foot loads.
Standard library only. No servo I/O. The CLI uses mm, seconds, degrees and N.
The Python API uses radians. The default frame is the fixed leg mount L.
"""
import argparse
import csv
from math import (asin, copysign, cos, degrees, hypot, inf, isfinite, pi,
                  radians, sin, sqrt)

from spider_math_hip import (G, MOUNTS, ZERO, body_fk, dot, fk2, jacobian,
                             joint_rates, load_torque, matvec, planted_velocity,
                             rz, sub)
from leg_frames import LEGS
from workspace import hip_caps
from workspace import (estimates, read_limits, joint_report, JOINTS)

# A numerical guard shared with the Step 6 inverse-rate routine. It does
# not define an engineering margin for the mechanism.
TOL = 1.e-8


def triple(v):
    out = tuple(v)
    if len(out) != 3 or not all(isfinite(x) for x in out):
        raise ValueError('Expected three finite numbers')
    return out


def singular_values(J):
    """Small one-sided Jacobi SVD. Orthogonal column lengths are singular values."""
    cols = list(zip(*J))
    # A rank-deficient matrix has a column tending to zero. Ignore its
    # direction below roundoff relative to the largest original column.
    floor_sq = max(dot(v,v) for v in cols)*1.e-30
    for _ in range(32):
        changed = False
        for i, j in ((0, 1), (0, 2), (1, 2)):
            a, b = cols[i], cols[j]
            u, m, n = dot(a,b), dot(a,a), dot(b,b)
            if min(m,n) <= floor_sq or abs(u) <= 1.e-14*sqrt(m)*sqrt(n):
                continue
            tau = (n-m)/(2*u)
            t = copysign(1.,tau)/(abs(tau)+hypot(1.,tau))
            c = 1./hypot(1.,t)
            s = t*c
            cols[i] = tuple(c*x-s*y for x,y in zip(a,b))
            cols[j] = tuple(s*x+c*y for x,y in zip(a,b))
            changed = True
        if not changed:
            break
    else:
        raise ArithmeticError('Singular value iteration failed')
    return tuple(sorted((sqrt(dot(v,v)) if dot(v,v)>floor_sq else 0. for v in cols), reverse=True))


def analyze(q, g=G):
    """Position Jacobian in L and frame-independent diagnostics."""
    h,k,a = triple(q)
    x,z = fk2(k,a,g)
    J = jacobian((h,k,a),g)
    sv = singular_values(J)
    reasons = []
    if abs(x) <= TOL*(g.L1+g.L2):
        reasons.append('x_EE is zero or numerically close to zero')
    if abs(cos(a)) <= TOL:
        reasons.append('cos(a) is zero or numerically close to zero')
    cond = inf if sv[-1]<=1.e-14*sv[0] else sv[0]/sv[-1]
    return dict(x=x, z=z, J=J, det=x*g.L1*g.L2*cos(a), sv=sv,
                condition=cond, inverse_blocks=reasons)


def jacobian_in_body(leg,q,g=G):
    """Relative foot velocity in B = J_B * qdot. The mount is fixed in B."""
    alpha = MOUNTS[leg].alpha
    return tuple(zip(*(rz(alpha,col) for col in zip(*jacobian(triple(q),g)))))


def relative_rates(leg,q,velocity_B,g=G):
    """Body-relative target velocity expressed in B -> rates in rad/s."""
    velocity_L = rz(-MOUNTS[leg].alpha,triple(velocity_B))
    return joint_rates(triple(q),velocity_L,g,tol=TOL)


def speed_factor(rates, caps):
    """One positive scale for the entire request. Both inputs use rad/s."""
    qd, bounds = triple(rates),triple(caps)
    if min(bounds) <= 0:
        raise ValueError('All speed magnitudes must be positive')
    return min([1.] + [b/abs(v) for b,v in zip(bounds,qd) if v != 0])


def stance_rates(poses,twist,g=G):
    """Stance subset with planted feet. The twist is (vx,vy,yaw rate)
    expressed in B, in mm/s and rad/s. Each pose may differ.
    """
    twist = triple(twist)
    out = {}
    for leg, q in poses.items():
        p_B = body_fk(MOUNTS[leg],triple(q),g)
        dpoint_B = planted_velocity(p_B,twist)
        out[leg] = relative_rates(leg,q,dpoint_B,g)
    return out


def angles_to_rad(seq):
    return tuple(map(radians,triple(seq)))


def display(v):
    return ' '.join('{:+12.5f}'.format(x if abs(x)>5.e-9 else 0.) for x in v)


def warnings(leg,q,limits,qd=None):
    """Separate differential solvability from joint position constraints."""
    missing,bad,_ = joint_report(leg,q,limits)
    if qd is not None:
        for j,pos,rate in zip(JOINTS,q,qd):
            if (leg,j) in limits:
                lo,hi=limits[leg,j]
                if (pos<=lo+1.e-10 and rate<-1.e-10) or (pos>=hi-1.e-10 and rate>1.e-10):
                    bad.append(j+' points out of its range')
    return missing,bad


def run(args,limits):
    g = G._replace(dy=args.dy)
    if not isfinite(g.dy):
        raise ValueError('dy must be finite')
    q = angles_to_rad(args.pose)
    state = analyze(q,g)
    stance = args.stance is not None
    legs = LEGS if stance else [args.leg or 'RM']
    if stance and (args.force is not None or args.leg or args.frame):
        raise ValueError('--stance uses all six mounts in body coordinates. Omit --force, --leg and --frame.')
    if args.min_sigma is not None and (not isfinite(args.min_sigma) or args.min_sigma < 0):
        raise ValueError('--min-sigma must be nonnegative and finite')
    caps = angles_to_rad(args.caps) if args.caps is not None else None
    if caps is not None and min(caps)<=0:
        raise ValueError('Every cap must be positive')
    print('Offline mathematics only. No device access. No speed, load or clearance guarantees.')
    print('Pose h k a [deg]',display(args.pose))
    print('x_EE = {:.6f} mm, cos(a) = {:+.8f}'.format(state['x'],cos(q[2])))
    print('det J = {:+.7g}   sigma_min = {:.6g} mm/rad   kappa_2 = {:.6g}'.format(
        state['det'],state['sv'][-1],state['condition']))
    if args.estimates:
        print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
    elif not args.limits:
        print('No position limits supplied. Use --estimates or --limits FILE to check them.')
    if caps is None:
        print('Speed limits not supplied. Rates are demands, not verified servo capabilities.')
    if state['x']<0 or abs(q[2])>pi/2:
        print('Outside the Step 6 home branch. This is a local calculation only.')
    if not stance:
        leg = legs[0]
        body = args.frame=='body'
        frame = 'B' if body else 'L'
        J = jacobian_in_body(leg,q,g) if body else state['J']
        print('{}  J_{} [mm/rad]    columns h k a'.format(leg,frame))
        for row in J:
            print(display(row))
        if args.force is not None:
            F = triple(args.force)
            F_L = rz(-MOUNTS[leg].alpha,F) if body else F
            tau = load_torque(q,F_L,g)
            print('External joint torque from force ON foot [N m]',display(tau))
            print('Opposing static torque for that force alone [N m]',display([-t for t in tau]))
    blocks = state['inverse_blocks'][:]
    if args.min_sigma is not None and state['sv'][-1]<args.min_sigma:
        blocks.append('sigma_min below supplied threshold')
    for reason in blocks:
        print('Inverse solve blocked: '+reason)
    if blocks and args.rates is None:
        print('No unique accepted inverse. A forward J * qdot calculation is still possible.')
        return 1
    if stance:
        vx,vy,yaw = triple(args.stance)
        velocities = (vx,vy,radians(yaw))
        rates=stance_rates({name:q for name in LEGS},velocities,g)
        print('All six feet planted. Same instantaneous joint pose for each leg.')
        print('Body twist [mm/s, mm/s, deg/s]',display(args.stance))
        print('Leg         hdot         kdot         adot   [deg/s]')
        for leg in LEGS:
            print(leg,display(map(degrees,rates[leg])))
    else:
        if args.rates is not None:
            qd = angles_to_rad(args.rates)
            print('Forward foot velocity in {} [mm/s]'.format(frame),display(matvec(J,qd)))
        else:
            vel = triple(args.velocity if args.velocity is not None else (0.,0.,20.))
            print('Requested relative foot velocity in {} [mm/s]'.format(frame),display(vel))
            qd = relative_rates(leg,q,vel,g) if body else joint_rates(q,vel,g,tol=TOL)
            error = sub(matvec(J,qd),vel)
            print('Forward velocity residual norm [mm/s] = {:.4g}'.format(sqrt(dot(error,error))))
        rates={leg:triple(qd)}
        print('hdot kdot adot [rad/s]',display(qd))
        print('hdot kdot adot [deg/s]',display(map(degrees,qd)))
    bad_pose=False
    for leg in legs:
        missing, bad = warnings(leg,q,limits,rates[leg])
        if bad:
            print(leg+' position or direction issue: '+', '.join(bad))
            bad_pose=True
        if args.limits and missing:
            print(leg+' unknown position intervals: '+', '.join(missing))
    if caps is not None:
        factor = min(speed_factor(v,caps) for v in rates.values())
        print('Common speed factor = {:.7g}'.format(factor))
        if factor<1.:
            print('Speed-limited demands only [deg/s]. Pose and path still require checks.')
            for leg in legs:
                print(leg,display(degrees(factor*r) for r in rates[leg]))
    return int(bad_pose)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--velocity',nargs=3,type=float,metavar=('VX','VY','VZ'),
                      help='Foot velocity relative to the body in mm/s. Default 0 0 20')
    mode.add_argument('--rates',nargs=3,type=float,metavar=('HD','KD','AD'),
                      help='Forward calculation from joint rates in deg/s')
    mode.add_argument('--stance',nargs=3,type=float,metavar=('VX','VY','YAW'),
                      help='All feet planted, body translation mm/s and yaw rate deg/s')
    mode.add_argument('--test',action='store_true',help='Run offline tests')
    p.add_argument('--leg',choices=LEGS,help='Selected leg. Default RM')
    p.add_argument('--frame',choices=('mount','body'),help='Frame for velocity and force. Default mount')
    p.add_argument('--pose',nargs=3,type=float,metavar=('H','K','A'),default=ZERO,
                   help='Signed angles in degrees. Default 0 0 0')
    p.add_argument('--force',nargs=3,type=float,metavar=('FX','FY','FZ'),
                   help='Optional external force on the selected foot in N')
    p.add_argument('--caps',nargs=3,type=float,metavar=('HMAX','KMAX','AMAX'),
                   help='Measured maximum speeds in deg/s for h, k, a')
    p.add_argument('--min-sigma',type=float,metavar='MM_PER_RAD',
                   help='Optional minimum singular value for inverse solve')
    p.add_argument('--dy',type=float,default=G.dy,help='Signed lateral offset in mm')
    src=p.add_mutually_exclusive_group()
    src.add_argument('--estimates',action='store_true',help='Use Step 6 provisional angle limits')
    src.add_argument('--limits',help='Step 6 CSV with position limits in degrees')
    args=p.parse_args()
    if args.test:
        from test_step7 import run_tests
        run_tests()
        return 0
    try:
        limits=hip_caps(read_limits(args.limits) if args.limits is not None else (estimates() if args.estimates else {}))
        return run(args,limits)
    except (ValueError,ArithmeticError,OSError,csv.Error) as exc:
        p.error(str(exc))


if __name__=='__main__':
    raise SystemExit(main())
