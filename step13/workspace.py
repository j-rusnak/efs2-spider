#!/usr/bin/env python3
"""Spider Robot, Step 6. Offline workspace and joint-limit calculator.

Distances in mm. The Python API uses radians. CSV and terminal use degrees.
Uses the branch from h=k=a=0 (outward x_EE and cos(a)>=0).
Run python3 workspace.py --help for options. No hardware I/O.
"""
import argparse
import csv
from collections import namedtuple
from math import cos, degrees, hypot, isfinite, radians, sin, sqrt

from spider_math_hip import G, MOUNTS, add, body_fk, fk2, ik3, sub, to_mount
from leg_frames import LEGS, home_targets, shifted_targets

JOINTS = ('h', 'k', 'a')
# Optional provisional data. The solver itself uses only the supplied bounds.
# These are signed angles from the whiteboard zero, in degrees.
HIP_DEG = {'LF': 40., 'RF': 40., 'LM': 30., 'RM': 30., 'LR': 40., 'RR': 40.}
HIP_NOTE = 'Hip travel from drawing zero in deg | LF RF LR RR +/-40 | LM RM +/-30'
ESTIMATES_DEG = {'k':(-35.,70.), 'a':(-30.,100.)}
COLUMNS = ('leg', 'joint', 'min_deg', 'max_deg', 'margin_deg')
# These two small numbers are floating-point tolerances, not safety margins.
EPS_MM = 1.e-8
EPS_RAD = 1.e-11
Check = namedtuple('Check', 'q x_EE D missing problems angular_clearance')
Edge = namedtuple('Edge', 'value leg reason')


def shared_limits(h_min=None, h_max=None, k_min=None, k_max=None,
                  a_min=None, a_max=None):
    """Common limits for all six legs. Inputs are radians. None means unknown."""
    limits = {}
    for joint, lo, hi in [('h',h_min,h_max), ('k',k_min,k_max), ('a',a_min,a_max)]:
        if lo is None and hi is None:
            continue
        if lo is None or hi is None or not (-radians(180) <= lo < hi <= radians(180)):
            raise ValueError('Expected a signed min and max for '+joint)
        for leg in LEGS:
            limits[leg,joint] = (lo,hi)
    return limits


def hip_caps(limits=None):
    """Measured per-mount travel is always an upper bound, even for a wider CSV."""
    result = {} if limits is None else dict(limits)
    for leg in LEGS:
        key = (leg, 'h')
        bound = radians(HIP_DEG[leg])
        lo, hi = result.get(key, (-bound, bound))
        if not (isfinite(lo) and isfinite(hi) and lo < hi):
            raise ValueError(leg+' invalid hip interval.')
        lo, hi = max(-bound, lo), min(bound, hi)
        if not lo < hi:
            raise ValueError(leg+' hip bounds do not overlap the confirmed interval.')
        result[key] = (lo, hi)
    return result


def estimates():
    """Confirmed hip travel, with provisional knees and ankles only for preview."""
    return hip_caps(shared_limits(k_min=radians(ESTIMATES_DEG['k'][0]),
                                  k_max=radians(ESTIMATES_DEG['k'][1]),
                                  a_min=radians(ESTIMATES_DEG['a'][0]),
                                  a_max=radians(ESTIMATES_DEG['a'][1])))


def template(filename, prefill=False):
    """Six distinct hips and two common rows. Never replace a file."""
    with open(filename, 'x', newline='', encoding='utf-8') as fp:
        out = csv.writer(fp)
        out.writerow(COLUMNS)
        for leg in LEGS:
            h = HIP_DEG[leg]
            out.writerow([leg, 'h', -h if prefill else '', h if prefill else '', ''])
        for j in ('k','a'):
            low, high = ESTIMATES_DEG[j] if prefill else (None,None)
            out.writerow(['ALL', j, low, high, ''])


def read_limits(filename):
    """Return a dict keyed by (leg,joint) of guarded, signed radian bounds."""
    values = {}
    seen = set()
    with open(filename, newline='', encoding='utf-8-sig') as fp:
        rows = csv.reader(fp, strict=True)
        if tuple(next(rows, [])) != COLUMNS:
            raise ValueError('Expected CSV columns ' + ','.join(COLUMNS))
        for row in rows:
            if not row:
                continue
            if len(row) != 5:
                raise ValueError('CSV line {} needs five columns'.format(rows.line_num))
            leg, joint, low, high, margin = (cell.strip() for cell in row)
            key = (leg, joint)
            tag = leg+' '+joint
            if leg not in LEGS+('ALL',) or joint not in JOINTS or key in seen:
                raise ValueError('Unknown or duplicate row '+tag)
            seen.add(key)
            if not (low or high or margin):
                continue
            if not (low and high):
                raise ValueError(tag+' needs both bounds, or leave all three fields blank')
            lo, hi, m = float(low), float(high), float(margin or 0)
            if not all(isfinite(v) for v in (lo, hi, m)):
                raise ValueError(tag+' needs finite numbers')
            if not (-180 <= lo < hi <= 180 and 0 <= 2*m < hi-lo):
                raise ValueError(tag+' needs signed bounds inside [-180,180] and a valid margin')
            values[key] = (radians(lo+m), radians(hi-m))
    # A specific measured row overrides a shared row, including a blank
    # override for an unverified individual joint.
    expanded = {}
    for leg in LEGS:
        for j in JOINTS:
            src = (leg,j) if (leg,j) in seen else ('ALL',j)
            if src in values:
                expanded[leg,j] = values[src]
    return expanded


def joint_report(leg, q, limits):
    issues, missing, clearance = [], [], {}
    for joint, angle in zip(JOINTS, q):
        pair = limits.get((leg, joint))
        if pair is None:
            missing.append(joint)
            continue
        lo, hi = pair
        clearance[joint] = min(angle-lo, hi-angle)
        if angle < lo-EPS_RAD:
            issues.append(joint+' below lower bound')
        if angle > hi+EPS_RAD:
            issues.append(joint+' above upper bound')
    return missing, issues, clearance


def assess(leg, p_B, limits, g=G, mounts=MOUNTS):
    """Check one target. Outside geometry raises ValueError.
    Missing bounds stay explicit. A singular point is never counted as regular.
    """
    if leg not in LEGS or len(p_B) != 3 or not all(isfinite(x) for x in p_B):
        raise ValueError('Expected leg and three finite body coordinates')
    mount = mounts[leg]
    X, Y, Z = to_mount(mount, p_B)
    rho = hypot(X, Y)
    if not isfinite(rho) or rho < abs(g.dy)-1.e-10:
        raise ValueError('Inside the hip offset or outside numeric range')
    x = sqrt(max(0., (rho-abs(g.dy))*(rho+abs(g.dy))))
    D = hypot(x-g.L0, Z+g.dz)
    lo, hi = abs(g.L1-g.L2), g.L1+g.L2
    if D < lo-EPS_MM or D > hi+EPS_MM:
        raise ValueError('D={:.5f} mm outside [{:.5f}, {:.5f}]'.format(D, lo, hi))
    q = ik3(X, Y, Z, g, branch=1, side=1)
    fk = body_fk(mount, q, g)
    err = sqrt(sum(v*v for v in sub(fk, p_B)))
    if not isfinite(err) or err > 1.e-6:
        raise ValueError('FK reconstruction failed')
    missing, problems, clearance = joint_report(leg, q, limits)
    if rho-abs(g.dy) <= EPS_MM:
        problems.append('hip singularity')
    if min(D-lo, hi-D) <= EPS_MM:
        problems.append('folded or extended singularity')
    return Check(q, x, D, missing, problems, clearance)


def check_all(targets, limits, g=G, mounts=MOUNTS):
    """Return independent results for six targets. No automatic substitutions."""
    if set(targets) != set(LEGS):
        raise ValueError('Supply exactly one target per leg')
    result = {}
    for leg in LEGS:
        try:
            result[leg] = assess(leg, targets[leg], limits, g, mounts)
        except ValueError as error:
            result[leg] = Check(None, None, None, [], [str(error)], {})
    return result


def geometry(g=G):
    """Lengths and outer boundaries for the drawing's zero pose."""
    x0, z0 = fk2(0., 0., g)
    Dmin, Dmax = abs(g.L1-g.L2), g.L1+g.L2
    xmax = g.L0+sqrt(Dmax**2-g.L2**2)
    Hmax = g.dz+sqrt(Dmax**2-g.L1**2)
    return x0, -z0, Dmin, Dmax, xmax, Hmax


def first_limit(leg, point_at, stops, limits, outer_reason, g, mounts):
    """Take segments ordered away from home. Each joint is monotone within
    each segment for the restricted paths used below. Never skip a reversal.
    Use the final geometry edge even when IK reaches a singular endpoint.
    """
    def complaints(t):
        pt = point_at(t)
        q = ik3(*to_mount(mounts[leg], pt), g=g)
        return joint_report(leg, q, limits)[1]
    first = complaints(0.)
    if first:
        raise ValueError(leg+' zero pose fails a supplied limit, '+first[0])
    start = 0.
    for stop in stops:
        failed = complaints(stop)
        if failed:
            left, right = start, stop
            for _ in range(52):
                mid = (left+right)/2.
                issues = complaints(mid)
                if issues:
                    right, failed = mid, issues
                else:
                    left = mid
            return Edge(left, leg, failed[0])
        start = stop
    return Edge(stops[-1], leg, outer_reason)


def first_edge(edges):
    edge = min(edges, key=lambda item: abs(item.value))
    tied = [e.leg for e in edges if abs(e.value-edge.value)<=EPS_MM and e.reason==edge.reason]
    return Edge(edge.value,'all' if len(tied)==len(LEGS) else '/'.join(tied),edge.reason)


def fore_aft(limits, direction=1, g=G, mounts=MOUNTS):
    """First common foot shift relative to a fixed body at the home height.
    Return a signed edge. Only geometry and supplied independent intervals count.
    """
    if direction not in (-1, 1):
        raise ValueError('Direction must be +1 or -1')
    x0, _, _, _, xmax, _ = geometry(g)
    home = home_targets(g, mounts)
    edges = []
    for leg in LEGS:
        alpha = mounts[leg].alpha
        B = x0*cos(alpha)-g.dy*sin(alpha)
        C = x0*sin(alpha)+g.dy*cos(alpha)
        # For this chassis, x(s) always exceeds L0, so there is no hidden
        # inner workspace gap along this line and yaw stays continuous.
        if C*C <= g.L0**2+g.dy**2 or not (0 < g.L1 < g.L2):
            raise ValueError('Layout outside the supported fore/aft derivation')
        end = -B+direction*sqrt(B*B+xmax*xmax-x0*x0)
        # x has an extremum at -B. On this slice k can also reverse where
        # x=x0, at 0 or -2B. Splitting here makes each joint monotone.
        cuts = [s for s in (-B, -2*B) if 0 < direction*s < abs(end)]
        stops = sorted(cuts+[end], key=abs)
        def at(s):
            return add(home[leg], (s, 0., 0.))
        edges.append(first_limit(leg, at, stops, limits, 'full extension', g, mounts))
    return first_edge(edges)


def raised_body(limits, g=G, mounts=MOUNTS):
    """First positive vertical body displacement for planted home feet."""
    _, H0, _, _, _, Hmax = geometry(g)
    home = home_targets(g, mounts)
    edges = []
    for leg in LEGS:
        def at(rise):
            return add(home[leg], (0., 0., -rise))
        edges.append(first_limit(leg, at, [Hmax-H0], limits, 'full extension', g, mounts))
    return first_edge(edges)


def lower_body(limits, g=G, mounts=MOUNTS):
    """Positive drop magnitude until a known limit or the knee plane."""
    if not (g.L1 < g.L2 < 2*g.L1):
        raise ValueError('The vertical reduction assumes L1 < L2 < 2 L1')
    home = home_targets(g, mounts)
    edges = []
    for leg in LEGS:
        def at(drop):
            return add(home[leg], (0., 0., drop))
        edges.append(first_limit(leg, at, [g.L2], limits, 'knee plane, scan ends', g, mounts))
    return first_edge(edges)


def outward(limits, g=G, mounts=MOUNTS):
    """Increase each local x_EE, keeping h=0 and z_EE=-H0 fixed."""
    x0, H0, _, _, xmax, _ = geometry(g)
    edges = []
    for leg in LEGS:
        m = mounts[leg]
        def at(delta):
            x = x0+delta
            return (m.bx+x*cos(m.alpha)-g.dy*sin(m.alpha),
                    m.by+x*sin(m.alpha)+g.dy*cos(m.alpha), m.bz-H0)
        edges.append(first_limit(leg, at, [xmax-x0], limits, 'full extension', g, mounts))
    return first_edge(edges)


def print_summary(limits, g):
    x0, H0, lo, hi, xmax, Hmax = geometry(g)
    print('Home x_EE = {:.3f} mm, hip-plane height H0 = {:.3f} mm'.format(x0, H0))
    print('Planar D range including singular edges = [{:.3f}, {:.3f}] mm'.format(lo, hi))
    print('At H0, outer x_EE = {:.3f} mm, outward change = {:.3f} mm'.format(xmax, xmax-x0))
    print('At home spread, outer height = {:.3f} mm, rise = {:.3f} mm'.format(Hmax, Hmax-H0))
    print('Outward home branch, all six legs, geometry plus supplied limits')
    left, right, up = fore_aft(limits, -1, g), fore_aft(limits, 1, g), raised_body(limits, g)
    down, out = lower_body(limits,g), outward(limits,g)
    for desc, edge in [('Feet backward', left), ('Feet forward', right), ('Body rise', up),
                       ('Body drop', down), ('Local outward', out)]:
        print('  {:14s} {:+10.4f} mm   {}   {}'.format(desc, *edge))
    print('Hip-plane H at home spread, H >= dz: {:.4f} to {:.4f} mm'.format(H0-down.value,H0+up.value))
    print('Local outer x_EE at H0 = {:.4f} mm'.format(x0+out.value))
    # On this line each yaw is monotone, so the extremes are at an endpoint.
    yaw = []
    for s in (left.value, right.value):
        for leg,pt in shifted_targets((s,0.,0.),g).items():
            yaw.append(degrees(ik3(*to_mount(MOUNTS[leg],pt),g=g)[0]))
    print('Shared h interval needed for this full fore/aft sweep: [{:+.4f}, {:+.4f}] deg'.format(min(yaw),max(yaw)))
    print('Path limits include only the checks shown. No walking stride is inferred.')


def print_checks(checks):
    print('Single pose only. Intermediate positions have not been checked.')
    print('Leg       h deg       k deg       a deg        D mm     Result')
    failed = False
    for leg, check in checks.items():
        failed |= bool(check.problems)
        if check.q is None:
            print(leg+'   '+', '.join(check.problems))
            continue
        angles = [degrees(t) if abs(t)>EPS_RAD else 0. for t in check.q]
        details = check.problems[:] or ['within tested bounds']
        if check.missing:
            details.append('unknown '+','.join(check.missing))
        if check.angular_clearance:
            j = min(check.angular_clearance, key=check.angular_clearance.get)
            slack = check.angular_clearance[j]
            details.append('{} clearance {:+.3f} deg'.format(j, 0. if abs(slack)<EPS_RAD else degrees(slack)))
        print('{:3s} {:11.4f} {:11.4f} {:11.4f} {:11.4f}     {}'.format(
              leg, *angles, check.D, ' | '.join(details)))
    return int(failed)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    action = p.add_mutually_exclusive_group()
    action.add_argument('--shift', nargs=3, type=float, metavar=('DX','DY','DZ'),
                        help='Shift all feet from home in body axes, mm')
    action.add_argument('--height', type=float, metavar='MM',
                        help='Set hip-plane height, keeping horizontal home positions')
    action.add_argument('--target', nargs=4, metavar=('LEG','X','Y','Z'),
                        help='One absolute body-frame foot position in mm')
    action.add_argument('--make-limits', metavar='CSV', help='Create shared limits CSV, optionally with --estimates')
    action.add_argument('--test', action='store_true', help='Run offline checks')
    source = p.add_mutually_exclusive_group()
    source.add_argument('--limits', metavar='CSV', help='Apply signed degree limits and optional margins')
    source.add_argument('--estimates', action='store_true',
                        help='Also use provisional knee and ankle angles.')
    p.add_argument('--require-all', action='store_true', help='Fail if any of the 18 bounds are unknown')
    p.add_argument('--dy', type=float, default=G.dy, help='Signed net lateral offset in mm')
    args = p.parse_args()
    try:
        if args.make_limits is not None:
            if args.limits:
                p.error('Use --estimates or omit it to generate a blank form')
            template(args.make_limits, args.estimates)
            print('Wrote six hip rows and shared knee and ankle rows. Use signed degrees relative to h=k=a=0.')
            return 0
        if args.test:
            from workspace_tests import run
            run()
            return 0
        if not isfinite(args.dy):
            p.error('dy must be finite')
        g = G._replace(dy=args.dy)
        limits = hip_caps(read_limits(args.limits) if args.limits is not None else {})
        print(HIP_NOTE)
        if args.estimates and args.require_all:
            p.error('The provisional knee and ankle values are not measured intervals.')
        if args.estimates:
            limits = estimates()
            for joint, (low,high) in ESTIMATES_DEG.items():
                label = 'unmeasured' if low is None else '[{:+g}, {:+g}] deg'.format(low,high)
                print('PROVISIONAL   All legs, {}   {}'.format(joint, label))
            print('Home branch only. A mechanical range past 90 deg does not remove the singularity.')
        print('OFFLINE   No servo commands. No collision, load, speed or stability checks.')
        print('Joint intervals provided: {}/18. Lateral offset dy = {:.3f} mm.'.format(len(limits), g.dy))
        if len(limits) < 18:
            print('INCOMPLETE   Unmeasured joints are unchecked. Ranges are upper bounds only.')
            if args.require_all:
                p.error('All 18 measured intervals are required by --require-all')
        if args.target:
            leg = args.target[0].upper()
            pt = tuple(map(float, args.target[1:]))
            return print_checks({leg:assess(leg,pt,limits,g)})
        if args.shift is not None or args.height is not None:
            if args.height is not None:
                if not isfinite(args.height) or args.height < 0:
                    p.error('Use a nonnegative hip height in mm')
                delta = (0., 0., geometry(g)[1]-args.height)
            else:
                delta = tuple(args.shift)
            return print_checks(check_all(shifted_targets(delta,g), limits,g))
        print_summary(limits, g)
        return 0
    except (ValueError, OSError, csv.Error, OverflowError) as exc:
        p.error(str(exc))


if __name__ == '__main__':
    raise SystemExit(main())
