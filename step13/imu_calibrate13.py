"""Step 13 level reference. Use in the same directory as imu_check13.py.

    python3 imu_calibrate13.py --bus 1
    python3 imu_calibrate13.py --bus 1 --tilt

The first run records a fixed direction reference and checks it with a new
level measurement. This bench correction includes any residual tilt and sensor error.
It preserves acceleration magnitude. No gain, offset or yaw is inferred.

Only the IMU is addressed. The bus is read-only. The result is a new local
bench profile, separate from the motion controller. The temporary startup gyro
bias is never saved for future use. Keep servos unpowered and support the plate.
"""
import argparse
import json
import math
import os
import sys
import time
from contextlib import closing
from datetime import datetime, timezone

from attitude11 import (Observer, calibrate, dR, force_angles, mean, norm,
                        raw_units, rotation, unit)
from imu_check13 import configuration, opened, poll, triple
from rigid import I, angles, dot, mv, sub
from statics import cross, require, vector

UP = (0., 0., 1.)

HZ = 50
DURATION = 2.5
LABEL = {'level': 'Plate LEVEL on a known level support',
         'left': 'Raise the LEFT side only (positive roll)',
         'right': 'Raise the RIGHT side only (negative roll)',
         'rear': 'Raise the REAR only, nose down (positive pitch)',
         'front': 'Raise the FRONT only, nose up (negative pitch)'}
AXIS = {'left': (0, 1), 'right': (0, -1), 'rear': (1, 1), 'front': (1, -1)}


def level_rotation(v):
    """Shortest rotation from a reference up vector to +Z. No yaw measurement."""
    z = unit(v)
    require(dot(z, UP) > math.cos(math.radians(5.)),
            'Apparent level error above 5 deg. Recheck the support and IMU axes.')
    ax = cross(z, UP)
    if norm(ax) < 1.e-12:
        return I
    return rotation(dR(unit(ax), math.atan2(norm(ax), dot(z, UP))))


def roll_pitch(v):
    return tuple(math.degrees(t) for t in force_angles(v))


def still(records):
    require(len(records) >= 80, 'Too few samples. Retry on an idle Jetson.')
    require(len({s.accel for s in records}) > 1 and len({s.gyro for s in records}) > 1,
            'Sensor stream appears frozen.')
    cal = calibrate(records, records[-1].t - records[0].t)
    a = [raw_units(r)[0] for r in records]
    require(max(norm(sub(v, cal.mean_force)) for v in a) < .04,
            'Acceleration varied too much. Support the plate and let it settle.')
    require(norm(sub(mean(a[:20]), mean(a[-20:]))) < .005,
            'Tilt drifted during capture. Use a fixed support.')
    return cal


def ask(prompt):
    answer = input(prompt).strip().lower()
    if answer in ('q', 'quit'):
        raise KeyboardInterrupt
    return answer


def acquire(bus, addr, pose, stage, R=I):
    """Prompt before each still interval. Only rejected intervals are repeated."""
    while True:
        print('\n{}   {}'.format(stage, LABEL[pose]))
        if pose != 'level':
            print('Use a secure support. Keep the other axis level. Stay within a safe tilt.')
        ask('Press Enter once stationary (q to stop) > ')
        print('Settling for 1 s, then measuring for 2.5 s...', flush=True)
        time.sleep(1.)
        with opened(bus, addr, HZ) as (ar, gr):
            seq = list(poll(bus, addr, ar, gr, HZ, DURATION))
        try:
            cal = still(seq)
            v = mv(R, cal.mean_force)
            rp = roll_pitch(v)
            print('Measured XYZ {} g   |a| {:.4f} g   roll {:+.2f}   pitch {:+.2f} deg'.format(
                triple(v), norm(v), *rp))
            if pose == 'level':
                require(math.degrees(math.acos(min(1., max(-1., unit(v)[2])))) < 5.,
                        'Level reading exceeds 5 deg. Check placement.')
            else:
                j, sign = AXIS[pose]
                require(rp[j] * sign > 2., 'Wrong sign or too small a tilt. Check the raised edge.')
                require(abs(rp[1-j]) < max(2., .15 * abs(rp[j])),
                        'Other axis is tilted too far. Level the cross axis.')
            return {'pose': pose, 'stage': stage, 'mean_g': cal.mean_force,
                    'samples': len(seq), 'range_g': ar, 'range_dps': gr}
        except ValueError as exc:
            print('Please retry this pose. {}'.format(exc))


def validate(rows):
    """Check an independent return; never fit to the last level reading."""
    require([r['pose'] for r in rows] == ['level', 'left', 'right', 'front', 'rear', 'level'],
            'Missing or out-of-order measurements.')
    require(len({(r['range_g'], r['range_dps']) for r in rows}) == 1,
            'IMU ranges changed during measurement.')
    values = [vector(r['mean_g'], 'mean acceleration') for r in rows]
    require(all(abs(norm(v)-1.) < .1 for v in values), 'Invalid stationary acceleration.')
    R = level_rotation(values[0])
    for row, v in zip(rows[1:-1], values[1:-1]):
        j, sign = AXIS[row['pose']]
        rp = roll_pitch(mv(R, v))
        require(sign * rp[j] > 2. and abs(rp[1-j]) < max(2., .15 * abs(rp[j])),
                'Check single-axis readings.')
    v = mv(R, values[-1])
    error = math.degrees(math.atan2(math.hypot(v[0], v[1]), v[2]))
    drift = abs(norm(v)-norm(values[0]))
    # These are local repeatability checks, chosen for this experiment.
    require(error <= .5 and drift <= .010,
            'Return changed by {:.3f} deg and {:.4f} g. Recheck the support.'.format(error, drift))
    return R, error, drift


def write_profile(path, device, rows):
    R, error, drift = validate(rows)
    data = dict(schema='spider-level-v1', created_utc=datetime.now(timezone.utc).isoformat(),
                device=device, poses=rows, R_trim=R, return_error_deg=error,
                return_change_g=drift, purpose='Level reference only. Raw gravity magnitude preserved.')
    text = json.dumps(data, allow_nan=False, indent=2) + '\n'
    # Use exclusive creation so a previous reference cannot be overwritten.
    with open(path, 'x', encoding='utf-8') as fp:
        fp.write(text)
    return error, drift


def load_profile(path, device):
    with open(path, encoding='utf-8') as fp:
        data = json.load(fp)
    require(data['schema'] == 'spider-level-v1', 'Wrong profile format.')
    require(data['device'] == device, 'IMU bus, address or configuration differs from the profile.')
    # Reproduce the rotation from the pose measurements and check the saved copy.
    R = validate(data['poses'])[0]
    saved = rotation(data['R_trim'])
    require(max(norm(sub(a,b)) for a,b in zip(R,saved)) < 1.e-8, 'Profile reference changed.')
    return R


def identify(bus, args):
    c = configuration(bus, args.address, HZ)
    return dict(bus=args.bus, address=args.address, who_am_i=c[0], accel_config=c[3],
                gyro_config=c[4], config=c[5], sample_div=c[6])


def capture(bus, args, device):
    print('Keep servo power off. Support the plate by its edges. Keep electronics clear.')
    print('Use small, secure tilts (roughly 10 degrees). No phone or exact angle needed.')
    print('Do not turn the assembly over. Type q at any prompt to stop.')
    rows = [acquire(bus, args.address, 'level', '1/6  Reference')]
    require(identify(bus, args) == device, 'Sensor settings changed at the first reading.')
    R = level_rotation(rows[0]['mean_g'])
    for i, pose in enumerate(('left','right','front','rear','level'), 2):
        label = '6/6  Return to the original support' if i == 6 else '{}/6  Direction check'.format(i)
        rows.append(acquire(bus, args.address, pose, label, R))
        require(identify(bus, args) == device, 'Sensor settings changed between readings.')
    print('\nPose          Roll      Pitch      |a|')
    for r in rows:
        v = mv(R, r['mean_g'])
        print('{:<8}  {:+8.3f}  {:+8.3f}   {:.4f} g'.format(r['pose'], *roll_pitch(v), norm(v)))
    error, drift = write_profile(args.profile, device, rows)
    print('Return error {:.3f} deg   gravity magnitude change {:.4f} g'.format(error, drift))
    print('Saved', args.profile)
    print('This is a level reference only. Gravity magnitude, sensor filters and servo control are unchanged.')


def preview(bus, args, device):
    R = load_profile(args.profile, device)
    print('Using saved level. Stay still for 2.5 seconds to estimate gyro bias.', flush=True)
    with opened(bus, args.address, HZ) as (ar, gr):
        stream = poll(bus, args.address, ar, gr, HZ, DURATION+12.)
        rows = []
        for r in stream:
            rows.append(r)
            if r.t >= DURATION:
                break
        obs = Observer(still(rows), R_BI=R)
        first = tuple(map(math.degrees, angles(obs.fix.R)))
        print('Initial roll {:+.2f} deg   pitch {:+.2f} deg'.format(*first[:2]))
        print('Gently tilt the plate, then put it back on its level support.', flush=True)
        report_at = DURATION
        for r in stream:
            fix = obs.step(r)
            if r.t >= report_at:
                roll, pitch, _ = map(math.degrees, angles(fix.R))
                print('Roll {:+6.2f} deg   pitch {:+6.2f} deg   |a| {:.3f} g'.format(
                    roll, pitch, norm(fix.accel)), flush=True)
                report_at += .25


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--bus', type=int, default=1)
    parser.add_argument('--address', type=lambda v:int(v,0), default=0x68, choices=(0x68,0x69))
    parser.add_argument('--profile', default='imu_level13.json', help='Profile to create or use')
    parser.add_argument('--tilt', action='store_true', help='Preview with an existing profile')
    args = parser.parse_args(argv)
    try:
        require(args.bus >= 0, 'Check bus number.')
        require(args.tilt or not os.path.exists(args.profile),
                'Profile exists. Use --tilt to preview or --profile NEW_NAME.json for a new reference.')
        try:
            from smbus2 import SMBus
        except ImportError:
            from smbus import SMBus
        with closing(SMBus(args.bus)) as bus:
            device = identify(bus, args)
            print('I2C bus {}   IMU 0x{:02x}   WHO_AM_I 0x{:02x}'.format(
                args.bus, args.address, device['who_am_i']))
            if args.tilt:
                preview(bus, args, device)
            else:
                capture(bus, args, device)
    except (KeyboardInterrupt, EOFError):
        print('\nStopped.')
        return 130
    except (ImportError, ValueError, OSError, KeyError, TypeError, IndexError) as exc:
        print('Stopped. {}'.format(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
