"""Read-only Step 13 bench preview using an existing imu_level13.json.

Place next to imu_calibrate13.py and imu_check13.py. From that directory run
    python3 imu_tilt13.py --bus 1
Keep the servo supply disconnected. Support the level plate until MOVE NOW.
If any startup attempt is rejected, the program saves the stationary readings
from this run in a new imu_start13_*.csv in the working directory on exit.
No reference capture, recalibration of level, filter writes or servo access.
"""
import argparse
import csv
import math
import sys
import tempfile
from contextlib import closing

from attitude11 import Observer, mean, norm, raw_units
from imu_calibrate13 import DURATION, HZ, identify, load_profile, still
from imu_check13 import opened, poll, triple
from rigid import angles, sub
from statics import require

SETTLE = 2.0
ATTEMPTS = 4
LIVE = 12.0
# These two limits only label the report. The installed still() is authoritative.
MEAN_LIMIT = math.radians(10.)
PEAK_LIMIT = math.radians(2.)


def measure(rows):
    """Use the same vector norms, units and time window as attitude11.calibrate."""
    acc, gyro = zip(*(raw_units(r) for r in rows))
    center = mean(gyro)
    dev = [sub(w, center) for w in gyro]
    distances = [norm(v) for v in dev]
    peak_at = max(range(len(rows)), key=distances.__getitem__)
    return dict(mean=norm(center), peak=distances[peak_at], at=peak_at,
                hits=sum(x >= PEAK_LIMIT for x in distances), residuals=dev,
                g=norm(mean(acc)), gyro=gyro)


def report(label, rows, stats):
    high_mean = stats['mean'] >= MEAN_LIMIT
    high_peak = stats['peak'] >= PEAK_LIMIT
    print('{} | mean {:.3f} deg/s | peak deviation {:.3f} deg/s | hits {}/{} | {:.4f} g'.format(
        label, math.degrees(stats['mean']), math.degrees(stats['peak']),
        stats['hits'], len(rows), stats['g']), flush=True)
    if high_mean:
        print('  Mean gyro vector reached the 10 deg/s limit.', flush=True)
    if high_peak:
        i = stats['at']
        print('  Peak at {:.3f} s, XYZ deviation {} deg/s. Limit 2 deg/s.'.format(
            rows[i].t - rows[0].t, triple(map(math.degrees, stats['residuals'][i]))),
            flush=True)


def save_trace(history):
    """Keep unedited counts as well as the diagnostic conversions."""
    with tempfile.NamedTemporaryFile('w', encoding='utf-8', newline='', dir='.',
                                     prefix='imu_start13_', suffix='.csv', delete=False) as out:
        w = csv.writer(out)
        w.writerow('window status elapsed_s ax ay az gx gy gz accel_range_g gyro_range_dps '
                   'gx_dps gy_dps gz_dps deviation_dps hit_2dps'.split())
        for label, status, rows, stats in history:
            for row, gyro, residual in zip(rows, stats['gyro'], stats['residuals']):
                w.writerow([label, status, row.t - rows[0].t, *row.accel, *row.gyro,
                            row.ar, row.gr, *map(math.degrees, gyro),
                            math.degrees(norm(residual)), int(norm(residual) >= PEAK_LIMIT)])
        return out.name


def assert_same(bus, args, device):
    require(identify(bus, args) == device, 'IMU setup changed. Stopping the preview.')


def display(stream, observer):
    start = observer.t
    print('MOVE NOW   Raise the left side gently, then lower it.', flush=True)
    cue = 0
    next_report = 0.
    tail = []
    for r in stream:
        elapsed = r.t - start
        fix = observer.step(r)
        roll, pitch, _ = map(math.degrees, angles(fix.R))
        if cue == 0 and elapsed >= 4.:
            print('NOSE DOWN   Raise the rear gently, then lower it.', flush=True)
            cue = 1
        if cue == 1 and elapsed >= 8.:
            print('LEVEL   Return to the original support and hold still.', flush=True)
            cue = 2
        if elapsed >= next_report:
            print('{:4.1f} s   roll {:+6.2f}   pitch {:+6.2f} deg   |a| {:.3f} g'.format(
                elapsed, roll, pitch, norm(fix.accel)), flush=True)
            next_report += .25
        if elapsed >= LIVE - 1.:
            tail.append((roll, pitch))
        if elapsed >= LIVE:
            break
    require(len(tail) >= 10, 'Incomplete preview.')
    r, p = mean(tail)
    print('Final 1 s mean   roll {:+.3f} deg   pitch {:+.3f} deg'.format(r, p))
    print('Preview complete. Saved level unchanged.')


def run(bus, args, history):
    device = identify(bus, args)
    R = load_profile(args.profile, device)
    print('Saved level loaded. Keep servo power off and hold still during startup.', flush=True)
    print('Checking mean <10 deg/s and peak deviation <2 deg/s. No sensor writes.')
    with opened(bus, args.address, HZ, wake=False) as (ar, gr):
        # Poll through the settling period. Its data is diagnostic only.
        warm = list(poll(bus, args.address, ar, gr, HZ, SETTLE))
        info = measure(warm)
        history.append(('settle', 'excluded', warm, info))
        report('Settling only', warm, info)
        for k in range(1, ATTEMPTS + 1):
            assert_same(bus, args, device)
            # One continuous clock for each candidate bias window and its preview.
            # Rejected windows are never spliced together or used by the observer.
            stream = poll(bus, args.address, ar, gr, HZ, DURATION + LIVE + .25)
            rows = []
            for r in stream:
                rows.append(r)
                if r.t >= DURATION:
                    break
            info = measure(rows)
            label = 'Trial {}/{}'.format(k, ATTEMPTS)
            report(label, rows, info)
            assert_same(bus, args, device)
            try:
                cal = still(rows)
            except ValueError as exc:
                history.append((label, 'rejected', rows, info))
                print('  Rejected. {}'.format(exc), flush=True)
                # A stale sensor stream or invalid timestamp is a hardware/timing
                # problem. Only repeat the original checks for a fresh still window.
                if not str(exc).startswith(('Startup rotation', 'Startup force',
                                            'Acceleration varied', 'Tilt drifted')):
                    raise
                if k < ATTEMPTS:
                    print('  Keep still. Collecting a new 2.5 s window.', flush=True)
                continue
            history.append((label, 'accepted', rows, info))
            obs = Observer(cal, R_BI=R)
            roll, pitch, _ = map(math.degrees, angles(obs.fix.R))
            print('Accepted. Initial roll {:+.3f} deg   pitch {:+.3f} deg'.format(roll, pitch))
            display(stream, obs)
            return True
    print('No window passed. Preview stayed off. Leave servo power disconnected.')
    return False


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bus', type=int, default=1)
    p.add_argument('--address', type=lambda s: int(s, 0), choices=(0x68, 0x69), default=0x68)
    p.add_argument('--profile', default='imu_level13.json')
    args = p.parse_args(argv)
    history = []
    try:
        require(args.bus >= 0, 'Check bus number.')
        try:
            from smbus2 import SMBus
        except ImportError:
            from smbus import SMBus
        with closing(SMBus(args.bus)) as bus:
            ok = run(bus, args, history)
        return 0 if ok else 1
    except KeyboardInterrupt:
        print('Stopped.')
        return 130
    except (ImportError, ValueError, OSError, KeyError, TypeError, IndexError) as exc:
        print('Stopped. {}'.format(exc), file=sys.stderr)
        return 1
    finally:
        if any(record[1] == 'rejected' for record in history):
            try:
                print('Saved startup trace', save_trace(history))
            except OSError as exc:
                print('Could not save the startup trace. {}'.format(exc), file=sys.stderr)


if __name__ == '__main__':
    raise SystemExit(main())
