#!/usr/bin/env python3
"""Bluetooth DualSense tests for the Jetson Spider Robot, Step 13.

Keep servo power disconnected. Install this file next to pad13.py (Pad v2),
imu_control13.py (Step 13 v5) and gait_timing13.py. Pair with bluetoothctl first.

  python3 wireless13.py                   # local Bluetooth and input status
  python3 wireless13.py --raw             # show live axes for 10 seconds
  python3 wireless13.py --map             # learn the Bluetooth controls
  python3 wireless13.py --check           # verify the saved Bluetooth controls
  python3 wireless13.py --walk --bus 1    # gamepad and live IMU, no PWM
  python3 wireless13.py --disconnect      # observe a deliberate controller shutdown

A Bluetooth profile is kept separately. There is no actuator mode, pairing
operation, automatic reconnect, or fallback to a USB or simulated gamepad.
"""
import argparse
import errno
import json
import os
import select
import shutil
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path

import pad13 as pad

BT = 5    # BUS_BLUETOOTH in linux/input.h
USB = 3
PROFILE = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'ps5_map13_bt.json')
INPUT = Path('/sys/class/input')
HIDRAW = Path('/sys/class/hidraw')
ROUTE = 'bluetooth-only'


def require(ok, message):
    if not ok:
        raise ValueError(message)


def describe_dev(node, dev):
    info = dev.info
    transport = {BT: 'Bluetooth', USB: 'USB'}.get(info.bustype, 'other')
    return '{} | {} | {} bus {} | {:04x}:{:04x}'.format(
        node, dev.name, transport, info.bustype, info.vendor, info.product)


def unit(node, dev):
    # Some python-evdev versions do not expose uniq. The sysfs value may
    # still be available. Never use a volatile event number as an identity.
    raw = getattr(dev, 'uniq', '') or ''
    if not raw:
        try:
            raw = (INPUT / os.path.basename(node) / 'device' / 'uniq').read_text()
        except OSError:
            return ''
    return str(raw).strip().lower()


def find_pad(stack, path='auto', listing=False):
    from evdev import InputDevice, ecodes, list_devices
    require(path == 'auto' or (path.startswith('/dev/input/event') and
            path[len('/dev/input/event'):].isdigit()), 'Use auto or /dev/input/eventN.')
    found = []
    errors = []
    for node in sorted(list_devices()) if path == 'auto' else [path]:
        try:
            dev = InputDevice(node)
        except OSError as exc:
            if path != 'auto':
                raise
            errors.append(str(exc))
            continue
        keep = False
        try:
            if not pad.playstation(dev):
                if path != 'auto':
                    raise ValueError('Unexpected device: '+str(dev.name))
                continue
            caps = dev.capabilities(absinfo=True)
            usable = len(pad.analog(caps, ecodes)) >= 4 and len(caps.get(ecodes.EV_KEY, ())) >= 4
            if listing:
                print(describe_dev(node, dev), '|', 'gamepad' if usable else 'auxiliary input')
            if dev.info.bustype != BT or not usable:
                if path != 'auto':
                    raise ValueError('Expected a Bluetooth gamepad. Got '+describe_dev(node, dev))
                continue
            stack.callback(dev.close)
            keep = True
            found.append((node, dev, ecodes))
        finally:
            if not keep:
                dev.close()
    if listing:
        print('Readable Bluetooth gamepads:', len(found))
        if errors:
            print('Some input nodes were inaccessible. Check the input group.')
        return found
    require(found, 'No readable Bluetooth DualSense. Unplug its USB cable and check pairing. '
            'Run python3 wireless13.py for status.')
    require(len(found) == 1, 'Multiple Bluetooth pads. Pass --device and one of '+
            ', '.join(t[0] for t in found))
    print('Selected', describe_dev(*found[0][:2]))
    return found[0]


def status():
    # Local status only. No adapter power changes, discovery or pairing.
    for args in (['systemctl', 'is-active', 'bluetooth'],
                 ['rfkill', 'list', 'bluetooth'],
                 ['bluetoothctl', 'list'], ['bluetoothctl', 'show']):
        if not shutil.which(args[0]):
            print(args[0], 'is not installed or not in PATH.')
            continue
        try:
            result = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, timeout=5)
            info = result.stdout.decode('utf-8', 'replace').strip()
            print(' '.join(args), '|', info or '(no output)')
        except (OSError, subprocess.TimeoutExpired) as exc:
            print(' '.join(args), '|', exc)
    adapters = sorted(p.name for p in Path('/sys/class/bluetooth').glob('hci[0-9]*')
                      if p.name[3:].isdigit())
    print('Kernel Bluetooth adapters:', ', '.join(adapters) or 'none')
    with ExitStack() as stack:
        find_pad(stack, listing=True)
    if not adapters:
        print('No kernel Bluetooth adapter detected. Check the Bluetooth service and Intel USB device.')
    else:
        print('After pairing in bluetoothctl, disconnect the controller cable and run:')
        print('  python3 wireless13.py --map')


def load(node, dev, ec):
    try:
        with open(PROFILE) as src:
            data = pad.validate(json.load(src), dev, ec)
        require(data.get('bt_unit') == unit(node, dev), 'Wireless controller identity changed.')
        return data
    except (OSError, ValueError, TypeError) as exc:
        raise ValueError('Bluetooth map unavailable ({}). Run python3 wireless13.py --map.'.format(exc))


def save(data):
    # Reuse the mapper atomic writer only inside this standalone program.
    require(data['device']['ids'][0] == BT and 'bt_unit' in data, 'Expected a Bluetooth profile.')
    old = pad.PROFILE
    require(os.path.realpath(old) != os.path.realpath(PROFILE), 'USB profile path collision.')
    try:
        pad.PROFILE = PROFILE
        pad.save(data)
    finally:
        pad.PROFILE = old


def reader(node, dev, ec):
    from jetson12 import USBPad
    data = load(node, dev, ec)
    # USBPad is the historical name of our common Linux event reader.
    # Passing the measured profile avoids loading the USB file.
    result = USBPad(dev, ec, 'ABS_RX', 'ABS_RY', profile=data)
    require(getattr(result, 'uses_live_axes', False), 'Install the Pad v2 input reader.')
    pad.describe(data)
    if not data['bt_unit']:
        print('No unique ID exposed. Matching device name, bus, IDs and capabilities only.')
    return result


def calibrate(path, mode):
    if mode != 'raw':
        print('Move the sticks and squeeze both triggers once, then release all controls.')
        input('Press Enter on the keyboard with everything released. ')
    with ExitStack() as stack:
        node, dev, ec = find_pad(stack, path)
        if mode == 'raw':
            pad.Learner(dev, ec).monitor()
            return
        if mode == 'map':
            learner = pad.Learner(dev, ec)
            try:
                data = learner.learn()
            except ValueError:
                learner.report()
                raise
            data['bt_unit'] = unit(node, dev)
        else:
            data = load(node, dev, ec)
        pad.describe(data)
        pad.verify(dev, ec, data)
        if mode == 'map':
            save(data)
            print('Saved', PROFILE)
        print('Bluetooth input PASS | sticks, neutral, X, Circle, L1 and R1 verified.')
        print('USB mapping unchanged.')


def walk(args):
    import imu_control13 as preview
    import gait_timing13 as timing

    def wireless_gamepad(stack, path):
        require(path == ROUTE, 'Expected the Bluetooth-only route.')
        node, dev, ec = find_pad(stack, args.device)
        result = reader(node, dev, ec)
        print('Using', os.path.basename(PROFILE), '| Bluetooth preview only. No PWM.')
        return result

    # Scope the input selection to this command. Retain v5's stop paths,
    # bus checks, timing checks and the optimized trial with offline replay.
    old = preview.gamepad
    preview.gamepad = wireless_gamepad
    try:
        return timing.main(['--live', '--device', ROUTE, '--bus', str(args.bus)])
    finally:
        preview.gamepad = old


def raw_monitor(stack, node):
    """Optional read-only traffic diagnostic for the *same* HID parent only."""
    try:
        event_path = (INPUT / os.path.basename(node) / 'device').resolve(strict=True)
        candidates = []
        for entry in HIDRAW.glob('hidraw[0-9]*'):
            parent = (entry / 'device').resolve(strict=True)
            if parent in event_path.parents and parent.name.startswith('0005:'):
                candidates.append('/dev/'+entry.name)
        if len(candidates) != 1:
            print('No unique matching hidraw node. Monitoring Linux disconnect only.')
            return None
        fd = os.open(candidates[0], os.O_RDONLY | os.O_NONBLOCK)
        stack.callback(os.close, fd)
        print('Optional Bluetooth report monitor:', candidates[0])
        return fd
    except (OSError, RuntimeError) as exc:
        print('Raw reports unavailable:', exc)
        print('Monitoring Linux disconnect only. No elevated privileges needed.')
        return None


def disconnect(path):
    """Observe OS removal while stationary. Never arm a controller or issue PWM."""
    with ExitStack() as stack:
        node, dev, ec = find_pad(stack, path)
        p = reader(node, dev, ec)
        fd = raw_monitor(stack, node)
        poll = select.poll()
        poll.register(dev.fd, select.POLLIN)
        start = time.monotonic()
        cutoff = start+45.
        count, largest = 0, 0.
        last = cue = None
        reason = None
        print('Leave the sticks centered and all buttons released. Wait for POWER OFF.', flush=True)
        while time.monotonic() < cutoff:
            flags = poll.poll(0)
            require(not any(f & select.POLLNVAL for _, f in flags), 'Invalid input descriptor.')
            if any(f & select.POLLHUP for _, f in flags):
                reason = 'input node hangup'
                break
            require(not any(f & select.POLLERR for _, f in flags), 'Input error. Shutdown unconfirmed.')
            try:
                value = p.get()
            except (OSError, ValueError) as exc:
                original = exc.__context__ if isinstance(exc, ValueError) else exc
                if getattr(original, 'errno', None) == errno.ENODEV or (
                        str(exc) == 'Gamepad disconnected' and not (INPUT / os.path.basename(node)).exists()):
                    reason = 'gamepad removed'
                    break
                raise
            require(not value.stop, 'Circle stop requested.')
            now = time.monotonic()
            if fd is not None:
                for _ in range(128):
                    try:
                        report = os.read(fd, 512)
                    except BlockingIOError:
                        break
                    except OSError:
                        fd = None
                        break
                    if not report:
                        fd = None
                        break
                    count += 1
                    if last is not None:
                        largest = max(largest, now-last)
                    last = now
            if cue is None:
                require(not value.hold and not value.pose and
                        max(abs(v) for v in value[:4]) <= .12, 'Start centered with L1 and R1 released.')
                if now-start >= 3.:
                    cue = now
                    if count >= 2:
                        print('Reports read in 3 s: {} | largest observed read gap {:.1f} ms'.format(
                            count, 1000.*largest))
                    else:
                        print('No continuous raw report stream verified.')
                    print('POWER OFF   Hold PS until the light turns off. Keep USB disconnected.', flush=True)
            time.sleep(.005)
        require(reason is not None, 'No Linux disconnect reported in 45 seconds. Check controller power.')
        require(cue is not None, 'Controller disappeared before the shutdown cue.')
        print('STOP   Linux reported {}. No automatic resume.'.format(reason))
        if last is not None and count >= 2:
            print('Last raw read to input exit {:.1f} ms. This is not a radio-loss latency bound.'.format(
                1000.*(time.monotonic()-last)))
        print('Reconnect with PS, then run python3 wireless13.py --check.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    for name, desc in (('status','Show adapter, service and controller status'),
                       ('raw','Show Bluetooth axes'), ('map','Learn a separate Bluetooth layout'),
                       ('check','Verify saved layout without saving'), ('walk','Run the optimized gait preview'),
                       ('disconnect','Test a deliberate shutdown, with no IMU or actuator operation')):
        mode.add_argument('--'+name, dest='mode', action='store_const', const=name, help=desc)
    parser.add_argument('--device', default='auto', help='auto or the Bluetooth /dev/input/eventN')
    parser.add_argument('--bus', type=int, default=1, help='IMU bus for --walk only')
    args = parser.parse_args(argv)
    print('Wireless 13 | Servo power must stay disconnected. No PWM. Ctrl+C exits.')
    try:
        if args.mode in (None, 'status'):
            status()
        elif args.mode == 'walk':
            return walk(args)
        elif args.mode == 'disconnect':
            disconnect(args.device)
        else:
            calibrate(args.device, args.mode)
        return 0
    except (KeyboardInterrupt, EOFError):
        print('Cancelled. No automatic resume.')
        return 130
    except (OSError, ValueError, TypeError, RuntimeError, KeyError, AttributeError, ImportError,
            IndexError, ArithmeticError) as exc:
        print('Stopped.', exc, file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
