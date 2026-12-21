#!/usr/bin/env python3
"""Step 13 | Compare the 3x3 leg singular-value calculation in a no-PWM preview.

Run beside the Step 13 v5 scripts. No arguments uses only simulated inputs.
  python3 gait_timing13.py
  python3 gait_timing13.py --live --device auto --bus 1

The live run uses the installed read-only IMU/gamepad walk. It tests a
specialization of the Step 7 Jacobi iteration only in this process. After a
normal L1 stop, replay the recorded times, sticks and orientations offline
through both controller versions. No saved calibration or source edits.
"""
import argparse
import math
import sys
import time
from contextlib import contextmanager
from math import copysign, hypot, sqrt

import step7
from loop12 import Controller, CENTER, RELEASED
from rigid import rpy
from workspace import estimates


def require(ok, message):
    if not ok:
        raise ValueError(message)


def _sq(v):
    x, y, z = v
    return x*x + y*y + z*z


def singular3(J):
    """Same 32-sweep cap, pair order, cutoff and rotations as Step 7.

    For three-element columns, replace generator-based dot products and
    per-entry zip loops with the explicit three scalar terms. Never skip a leg.
    """
    cols = list(zip(*J))
    if len(cols) != 3 or len(cols[0]) != 3:
        raise ValueError('The timing trial needs a 3x3 position Jacobian.')
    floor_sq = max(_sq(cols[0]), _sq(cols[1]), _sq(cols[2])) * 1.e-30
    for _ in range(32):
        changed = False
        for i, j in ((0, 1), (0, 2), (1, 2)):
            a, b, c = cols[i]
            x, y, z = cols[j]
            u = a*x + b*y + c*z
            m = a*a + b*b + c*c
            n = x*x + y*y + z*z
            if min(m, n) <= floor_sq or abs(u) <= 1.e-14*sqrt(m)*sqrt(n):
                continue
            tau = (n-m)/(2*u)
            t = copysign(1., tau)/(abs(tau)+hypot(1., tau))
            co = 1./hypot(1., t)
            si = t*co
            cols[i] = (co*a-si*x, co*b-si*y, co*c-si*z)
            cols[j] = (si*a+co*x, si*b+co*y, si*c+co*z)
            changed = True
        if not changed:
            break
    else:
        raise ArithmeticError('Singular value iteration failed')
    sq = (_sq(cols[0]), _sq(cols[1]), _sq(cols[2]))
    return tuple(sorted((sqrt(v) if v > floor_sq else 0. for v in sq), reverse=True))


@contextmanager
def routine(fn):
    # step7.analyze resolves its solver at call time. Scope this substitution
    # to one single-process CLI trial and restore it on every exit.
    old = step7.singular_values
    step7.singular_values = fn
    try:
        yield
    finally:
        step7.singular_values = old


def preflight():
    from spider_math_hip import jacobian
    # Include drawing zero, both singular bends, and near-singular cases.
    for h in (-.4, 0., .4):
        for k in (-.35, 0., .5):
            for a in (-math.pi/2, -.4, 0., .6, math.pi/2-1.e-8, math.pi/2):
                matrix = jacobian((h, k, a))
                ref = step7.singular_values(matrix)
                test = singular3(matrix)
                require(len(ref) == len(test) == 3 and all(
                    math.isfinite(v) and abs(u-v) <= 1.e-9 for u, v in zip(ref, test)),
                    'Jacobian comparison failed. No live test started.')


def synthetic():
    """Representative forward movement with a small, deterministic tilt input."""
    ctrl = Controller(limits=estimates())
    data = []
    with routine(singular3):
        for i in range(566):
            t = i*.02
            p = RELEASED if i == 0 else (CENTER._replace(ly=-.55) if 75 < i < 336 else CENTER)
            R = rpy(.0008*math.sin(.17*i), .001*math.cos(.25*i), 0.)
            frame = ctrl.step(t, p, R)
            data.append((t, p, R, frame))
    return data


def live(args):
    import imu_control13 as preview
    require(preview.Controller is Controller and hasattr(preview, 'Walk'),
            'Expected the Step 13 v5 gait preview.')
    require(args.bus >= 0 and args.device.strip(), 'Check --bus and --device.')
    data = []

    class Record(Controller):
        def step(self, t, pad, R):
            # An L1 release still raises and is handled by the original Walk.
            frame = super().step(t, pad, R)
            data.append((t, pad, R, frame))
            return frame

    print('Timing trial | Keep servo power disconnected. Plate level and still.')
    print('After RELEASE, let the offline comparison finish. No more input is needed.', flush=True)
    with routine(singular3):
        preview.Controller = Record
        try:
            rc = preview.main(['--live','--walk','--device',args.device,'--bus',str(args.bus)])
        finally:
            preview.Controller = Controller
    return rc, data


def replay(data, fn):
    ctrl = Controller(limits=estimates())
    elapsed = []
    max_angle = max_sigma = 0.
    with routine(fn):
        for n, (t, pad, R, ref) in enumerate(data):
            start = time.perf_counter()
            frame = ctrl.step(t, pad, R)
            ms = 1000.*(time.perf_counter() - start)
            if ref is None:
                require(frame is None, 'Startup mismatch on sample {}'.format(n+1))
                continue
            require(frame is not None and not frame.pulses and not ref.pulses,
                    'Missing frame or unexpected PWM data.')
            elapsed.append(ms)
            require(frame.state == ref.state and frame.stance == ref.stance
                    and frame.pose == ref.pose and frame.feet == ref.feet
                    and frame.margin == ref.margin and len(frame.q) == 18
                    and frame.q.keys() == ref.q.keys(), 'Plan mismatch on sample {}'.format(n+1))
            da = max(abs(frame.q[k]-ref.q[k]) for k in ref.q)
            ds = abs(frame.sigma-ref.sigma)
            require(da <= 1.e-12 and ds <= 1.e-9,
                    'Target or singular-value mismatch on sample {}'.format(n+1))
            max_angle, max_sigma = max(max_angle, da), max(max_sigma, ds)
    require(elapsed, 'No active frames to compare.')
    return elapsed, max_angle, max_sigma


def comparison(data):
    print('Offline replay | Same timestamps, inputs and orientations. Controller time only.', flush=True)
    original = step7.singular_values
    totals = {'Original': [], 'Trial': []}
    da = ds = 0.
    # Balance run order to reduce sensitivity to clock changes and warm-up.
    for label in ('Original','Trial','Trial','Original'):
        fn = original if label == 'Original' else singular3
        values, a, s = replay(data, fn)
        totals[label].extend(values)
        da, ds = max(da, a), max(ds, s)
    means = {}
    for label in ('Original','Trial'):
        values = sorted(totals[label])
        means[label] = sum(values)/len(values)
        print('  {:8s} mean {:.3f} ms | p99 {:.3f} ms | max {:.3f} ms'.format(
            label, means[label], values[math.ceil(.99*len(values))-1], values[-1]))
    if means['Original'] > 0:
        print('Controller time change {:+.1f}%'.format(100.*(means['Trial']/means['Original']-1.)))
    print('Replay PASS | {} active frames x 18 targets | max angle difference {:.3g} deg | '
          'max min-sigma difference {:.3g} mm/rad'.format(
              len(values)//2, math.degrees(da), ds))
    print('Replay excludes sensor, gamepad and PWM time. Use the live >=20 ms count for preview timing.')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                allow_abbrev=False)
    p.add_argument('--live', action='store_true', help='Use the v5 IMU and physical pad preview')
    p.add_argument('--device', default='auto')
    p.add_argument('--bus', type=int, default=1)
    args = p.parse_args(argv)
    try:
        preflight()
        if args.live:
            rc, data = live(args)
            if rc:
                return rc
        else:
            print('Simulated timing test. No hardware opened.')
            data = synthetic()
        comparison(data)
        return 0
    except KeyboardInterrupt:
        print('Cancelled.')
        return 130
    except (ArithmeticError, AttributeError, ValueError, TypeError, KeyError, IndexError,
            ImportError, OSError, RuntimeError) as exc:
        print('Stopped. {}'.format(exc), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
