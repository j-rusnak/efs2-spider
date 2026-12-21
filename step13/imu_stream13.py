"""Step 13. Continuous, read-only IMU test. Use in the existing step13 folder.

    python3 imu_stream13.py --bus 1
    python3 imu_stream13.py --bus 1 --tilt

The default test is stationary for about 12 seconds. Tilt mode waits for
one valid stationary window, then prompts for motion. Keep servo power off.
A saved level profile is required. The profile and hardware are never written.
"""
import argparse
import math
import sys
from contextlib import closing

from attitude11 import Observer
from imu_calibrate13 import DURATION, HZ, identify, load_profile, still
from imu_check13 import opened, poll
from imu_tilt13 import ATTEMPTS, LIVE, SETTLE, display, measure, report, save_trace
from rigid import angles
from statics import require


def paced(samples):
    """Also enforce the existing 100 ms maximum interval across boundaries."""
    last = None
    for sample in samples:
        if last is not None:
            require(0 < sample.t-last <= .1000000001,
                    'Timestamp gap or reversal. Repeat with the Jetson idle.')
        last = sample.t
        yield sample


def take(stream, duration):
    """Partition without resampling. Include both endpoints and share no rows."""
    rows = []
    for sample in stream:
        rows.append(sample)
        if sample.t - rows[0].t >= duration:
            return rows
    raise ValueError('The IMU stream ended before this window was complete.')


def summarize(rows, label, history):
    info = measure(rows)
    # Only the existing stationary test may authorize the preview. Do not
    # trim any outlier, first sample or time interval in a candidate window.
    try:
        cal = still(rows)
    except ValueError as exc:
        history.append((label, 'rejected', rows, info))
        why = str(exc)
        if not why.startswith(('Startup rotation', 'Startup force',
                               'Acceleration varied', 'Tilt drifted')):
            raise
        return None, why
    history.append((label, 'accepted', rows, info))
    return cal, ''


def lines(record, why):
    label, status, rows, stats = record
    report(label, rows, stats)
    i = stats['at']
    print('  {} | first deviation {:.3f} deg/s | peak sample {}/{}'.format(
          status.upper(), math.degrees(math.sqrt(sum(x*x for x in stats['residuals'][0]))),
          i+1, len(rows)))
    if why:
        print('  ' + why)


def run(bus, args, history):
    device = identify(bus, args)
    R = load_profile(args.profile, device)
    print('Saved level loaded. Keep servo power disconnected.')
    if args.tilt:
        print('Stay still through startup. Wait for the motion prompt.', flush=True)
    else:
        print('Keep the plate completely still for about 12 seconds. No tilt in this test.',
              flush=True)
    # One setup check before settling and one at the end. The sampling loop
    # below issues only 14-byte IMU data bursts, even across rejected windows.
    groups = []
    previewed = False
    with opened(bus, args.address, HZ, wake=False) as (ar, gr):
        require(identify(bus, args) == device, 'Settings changed before settling.')
        budget = SETTLE + ATTEMPTS*(DURATION+.25) + LIVE + 1.
        stream = paced(poll(bus, args.address, ar, gr, HZ, budget))
        warm = take(stream, SETTLE)
        if not args.tilt:
            # Assess after sampling, so neither reporting nor computation
            # pauses the stationary acquisition at any of its boundaries.
            groups = [take(stream, DURATION) for _ in range(ATTEMPTS)]
        else:
            history.append(('settle', 'excluded', warm, measure(warm)))
            for k in range(ATTEMPTS):
                rows = take(stream, DURATION)
                cal, why = summarize(rows, 'Trial {}/{}'.format(k+1, ATTEMPTS), history)
                lines(history[-1], why)
                if cal is None:
                    if k + 1 < ATTEMPTS:
                        print('Keep still. Continuing on the same stream.', flush=True)
                    continue
                observer = Observer(cal, R_BI=R)
                roll, pitch, _ = map(math.degrees, angles(observer.fix.R))
                print('Initial roll {:+.3f} deg   pitch {:+.3f} deg'.format(roll, pitch))
                display(stream, observer)
                previewed = True
                break
    # opened() verifies the sensor configuration when the context exits.
    require(identify(bus, args) == device, 'Setup changed. Disregard this run.')
    if args.tilt:
        if not previewed:
            print('No valid window. Motion preview stayed off.')
        else:
            print('Final configuration check passed.')
        return previewed

    history.append(('settle', 'excluded', warm, measure(warm)))
    report('Settling only', warm, history[0][3])
    for k, rows in enumerate(groups, 1):
        _, why = summarize(rows, 'Trial {}/{}'.format(k, ATTEMPTS), history)
        lines(history[-1], why)
    windows = history[1:]
    accepted = sum(s == 'accepted' for _,s,_,_ in windows)
    complete = sum(len(rows) for _,_,rows,_ in windows)
    first_hits = sum(info['hits'] > 0 and info['at'] == 0 for _, _, _, info in windows)
    print('Stationary result {}/{} accepted | {} samples tested | first-sample peaks at or over limit {}/{}'.format(
        accepted, ATTEMPTS, complete, first_hits, ATTEMPTS))
    print('Saved level and sensor settings unchanged.')
    return accepted == ATTEMPTS


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bus', type=int, default=1)
    p.add_argument('--address', type=lambda s:int(s,0), choices=[0x68,0x69], default=0x68)
    p.add_argument('--profile', default='imu_level13.json')
    p.add_argument('--tilt', action='store_true', help='Use the first valid window for a tilt preview')
    args = p.parse_args(argv)
    history = []
    try:
        require(args.bus >= 0, 'Check the bus number.')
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
        print('Stopped. Disregard this run. {}'.format(exc), file=sys.stderr)
        return 1
    finally:
        if any(entry[1] == 'rejected' for entry in history):
            try:
                print('Saved new startup trace', save_trace(history))
            except OSError as exc:
                print('Could not save the startup trace. {}'.format(exc), file=sys.stderr)


if __name__ == '__main__':
    raise SystemExit(main())
