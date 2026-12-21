#!/usr/bin/env python3
"""Spider Robot, steps 4 and 5. Compute all six feet in body coordinates.

Use millimeters and radians in Python. Display angles are degrees.
Run leg_frames.py in the step13 directory. No device access or servo commands.

Examples
    python3 leg_frames.py
    python3 leg_frames.py --shift 20 0 0
    python3 leg_frames.py --shift 0 0 10 --leg RF
    python3 leg_frames.py --target RM 10 -216 -145
    python3 leg_frames.py --dy 0 --shift 20 0 0
"""
import argparse
from math import degrees, hypot, isfinite, sqrt

from spider_math_hip import (G, MOUNTS, ZERO, add, sub, fk2,
                             ik3, to_mount, body_fk)

LEGS = ('LF', 'RF', 'LM', 'RM', 'LR', 'RR')


def home_targets(g=G, mounts=MOUNTS):
    """Every leg at h=k=a=0. Coordinates are relative to the body center."""
    return {name: body_fk(mounts[name], ZERO, g) for name in LEGS}


def shifted_targets(delta_B, g=G, mounts=MOUNTS):
    """Translate all feet relative to the body, keeping the chassis fixed."""
    return {leg: add(p, delta_B) for leg, p in home_targets(g, mounts).items()}


def solve_body_targets(targets_B, g=G, mounts=MOUNTS):
    """Map six body-frame targets (mm) to (h, k, a) in radians.

    Uses the outward solution and the ankle bend connected to zero.
    Geometric check only. No servo, travel, contact, or collision model.
    """
    if set(targets_B) != set(LEGS):
        raise ValueError('Expected one target each for ' + ', '.join(LEGS))
    angles = {}
    for leg in LEGS:
        m = mounts[leg]
        p_B = tuple(targets_B[leg])
        if len(p_B) != 3 or not all(isfinite(v) for v in p_B):
            raise ValueError(leg+' needs three finite body coordinates')
        try:
            # Step 5, inverse. Remove the fixed mount transform.
            X_L, Y_L, Z_L = to_mount(m, p_B)
            # Step 4, inverse. Solve hip yaw, then call the planar solver.
            q = ik3(X_L, Y_L, Z_L, g)
            # Steps 4 and 5, forward. Reconstruct the requested point.
            reconstructed = body_fk(m, q, g)
            err = sqrt(sum(v*v for v in sub(reconstructed, p_B)))
            if not isfinite(err) or err > 1e-7:
                raise ValueError('Forward check failed, error {} mm'.format(err))
        except ValueError as exc:
            raise ValueError('{}: {}'.format(leg, exc))
        angles[leg] = q
    return angles


def numbers(values):
    return ' '.join('{:10.4f}'.format(x if abs(x) > 5e-5 else 0.) for x in values)


def show_leg(leg, p_B, q, g=G, mounts=MOUNTS):
    """Print the intermediate quantities in order, using the notebook signs."""
    m = mounts[leg]
    h, k, a = q
    X_L, Y_L, Z_L = to_mount(m, p_B)
    x_EE, z_EE = fk2(k, a, g)
    D = hypot(x_EE - g.L0, z_EE + g.dz)
    print('\n{}   Body to mount to rotating hip'.format(leg))
    print('  Hip position b in B, mm  ', numbers(m[:3]))
    print('  Fixed yaw alpha, deg     ', numbers([degrees(m.alpha)]))
    print('  Foot minus hip in B, mm  ', numbers(sub(p_B, m[:3])))
    print('  Mount X_L, Y_L, Z_L, mm  ', numbers((X_L, Y_L, Z_L)))
    print('  Yaw h, deg               ', numbers([degrees(h)]))
    print('  Hip x_EE, dy, z_EE, mm   ', numbers((x_EE, g.dy, z_EE)))
    print('  Planar K to EE, D, mm    ', numbers([D]))
    print('  Solved h, k, a, rad      ', numbers(q))
    print('  FK back in B, mm         ', numbers(body_fk(m, q, g)))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--shift', type=float, nargs=3, metavar=('DX','DY','DZ'),
                      help='Translate all feet from home in body axes, mm')
    mode.add_argument('--target', nargs=4, metavar=('LEG','X','Y','Z'),
                      help='Set one absolute body target in mm, keep the rest at home')
    parser.add_argument('--leg', choices=LEGS, help='Print the intermediate steps for this leg')
    parser.add_argument('--dy', type=float, default=G.dy, help='Signed lateral offset, mm')
    args = parser.parse_args()
    try:
        g = G._replace(dy=args.dy)
        targets = shifted_targets(args.shift or ZERO, g)
        detail = args.leg
        if args.target:
            leg = args.target[0].upper()
            if leg not in LEGS:
                parser.error('Unknown leg. Choose ' + ', '.join(LEGS))
            targets[leg] = tuple(map(float, args.target[1:]))
            detail = detail or leg
        angles = solve_body_targets(targets, g)
        print('Geometry only. No servo commands. Signed dy = {:.3f} mm.'.format(g.dy))
        print('Body axes +X forward, +Y left, +Z up. Hip yaw is positive CCW from above.')
        print('Leg       X_B mm     Y_B mm     Z_B mm       h deg      k deg      a deg')
        errors = []
        for leg in LEGS:
            p, q = targets[leg], angles[leg]
            print('{:3}   {}  {}'.format(leg, numbers(p), numbers(map(degrees, q))))
            errors.append(sqrt(sum(v*v for v in sub(body_fk(MOUNTS[leg], q, g), p))))
        print('Largest position error after forward check = {:.3g} mm'.format(max(errors)))
        show_leg(detail or 'RM', targets[detail or 'RM'], angles[detail or 'RM'], g)
    except ValueError as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
