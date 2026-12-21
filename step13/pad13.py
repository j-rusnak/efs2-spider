#!/usr/bin/env python3
"""Learn a DualSense layout from evdev. Controller input only, no IMU or PWM.

Run from the installed Step 13 directory with servo power disconnected.
  python3 pad13.py --device auto
  python3 pad13.py --device auto --check
  python3 pad13.py --device auto --raw
The walk preview uses the saved profile automatically. Ctrl+C cancels.
"""
import argparse
import json
import math
import os
import select
import statistics
import struct
import tempfile
import time
from collections import namedtuple
from contextlib import ExitStack

PROFILE = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'ps5_map13.json')
BUTTONS = ('Circle', 'X', 'L1', 'R1')
STICKS = (('LX', 'LEFT', 'RIGHT', 'LEFT'), ('LY', 'LEFT', 'UP', 'DOWN'),
          ('RX', 'RIGHT', 'RIGHT', 'LEFT'), ('RY', 'RIGHT', 'UP', 'DOWN'))
SCHEMA = 'spider-pad-1'


def need(ok, message):
    if not ok:
        raise ValueError(message)


class LiveAxes:
    """Read current Linux ABS state on the Jetson, including on older python-evdev.

    InputDevice.capabilities() is for static codes and ranges only. Use the
    same live query for every learning, verification and control-loop sample.
    """
    Info = namedtuple('Info', 'value min max fuzz flat resolution')
    # linux/input.h: EVIOCGABS(n) = _IOR('E', 0x40+n, struct input_absinfo).
    # Linux arm64 and x86 use asm-generic _IOC and six signed 32-bit fields.
    fmt = struct.Struct('=6i')
    request = (2 << 30) | (fmt.size << 16) | (ord('E') << 8) | 0x40
    zeros = bytes(fmt.size)

    def __init__(self, dev, ranges):
        import fcntl
        self.ioctl = fcntl.ioctl
        self.dev = dev
        self.bounds = {k: (lo, hi) for k, lo, hi in ranges}

    def absinfo(self, code):
        need(type(code) is int and 0 <= code < 16 and code in self.bounds,
             'Unknown analog axis.')
        try:
            raw = self.ioctl(self.dev.fd, self.request + code, self.zeros)
        except OSError as exc:
            raise ValueError('Live EVIOCGABS read failed on axis {}. {}'.format(code, exc))
        info = self.Info(*self.fmt.unpack(raw))
        need((info.min, info.max) == self.bounds[code], 'Controller axis range changed.')
        need(info.min <= info.value <= info.max, 'Controller axis outside its range.')
        return info


def playstation(dev):
    name = (getattr(dev, 'name', '') or '').lower()
    return any(s in name for s in ('dualsense', 'wireless controller', 'playstation'))


def analog(caps, ec):
    # Exclude hats, motion and touch axes. Triggers may be here at this stage.
    return {int(k): v for k, v in caps.get(ec.EV_ABS, ())
            if 0 <= k < 16 and v.max-v.min >= 16}


def discover(stack, path):
    from evdev import InputDevice, ecodes, list_devices
    found = []
    for node in sorted(list_devices()) if path == 'auto' else [path]:
        try:
            dev = InputDevice(node)
            keep = False
            try:
                if not playstation(dev):
                    if path != 'auto':
                        raise ValueError('Select the DualSense gamepad, got '+str(dev.name))
                    continue
                caps = dev.capabilities(absinfo=True)
                if len(analog(caps, ecodes)) >= 4 and len(caps.get(ecodes.EV_KEY, ())) >= 4:
                    stack.callback(dev.close)
                    found.append((node, dev))
                    keep = True
            finally:
                if not keep:
                    dev.close()
        except OSError:
            if path != 'auto':
                raise
    need(found, 'No readable DualSense gamepad. Check USB and python3 step12.py --list-inputs.')
    need(len(found) == 1, 'Multiple pads. Choose --device from '+str([n for n, d in found]))
    return found[0][0], found[0][1], ecodes


def signature(dev, ec):
    caps = dev.capabilities(absinfo=True)
    info = getattr(dev, 'info', None)
    return dict(name=dev.name,
                ids=[getattr(info, k, None) for k in ('bustype', 'vendor', 'product', 'version')],
                ranges=sorted([k, int(a.min), int(a.max)] for k, a in analog(caps, ec).items()),
                keys=sorted(int(k) for k in caps.get(ec.EV_KEY, ())))


def validate(data, dev, ec):
    need(isinstance(data, dict) and data.get('schema') == SCHEMA, 'Invalid mapping format.')
    sig = signature(dev, ec)
    need(data.get('device') == sig, 'The saved controller or its evdev layout has changed.')
    bounds = {k: (lo, hi) for k, lo, hi in sig['ranges']}
    axes, centers, signs = (data.get(k) for k in ('axes', 'centers', 'signs'))
    need(all(isinstance(v, list) and len(v) == 4 for v in (axes, centers, signs)),
         'Expected four axes, centers and signs.')
    need(all(type(k) is int and k in bounds for k in axes) and len(set(axes)) == 4,
         'Missing or repeated stick axes.')
    for k, c, s in zip(axes, centers, signs):
        lo, hi = bounds[k]
        need(type(c) in (float, int) and lo < c < hi and .30 <= (c-lo)/(hi-lo) <= .70,
             'Axis {} has an invalid center.'.format(k))
        need(type(s) is int and s in (-1, 1), 'Invalid axis sign.')
    keys = data.get('buttons')
    need(isinstance(keys, dict) and set(keys) == set(BUTTONS)
         and all(type(k) is int and k in sig['keys'] for k in keys.values())
         and len(set(keys.values())) == 4, 'Missing or repeated buttons.')
    return data


def load(dev, ec):
    try:
        with open(PROFILE) as src:
            return validate(json.load(src), dev, ec)
    except (OSError, ValueError, TypeError) as exc:
        raise ValueError('Cannot use ps5_map13.json ({}). Run python3 pad13.py --device auto.'.format(exc))


def save(data):
    # Replace only after the complete reader check. Never touch imu_level13.json.
    fd, temp = tempfile.mkstemp(dir=os.path.dirname(PROFILE), prefix='.ps5-map-')
    try:
        with os.fdopen(fd, 'w') as out:
            json.dump(data, out, indent=2, sort_keys=True, allow_nan=False)
            out.write('\n')
        os.replace(temp, PROFILE)
    finally:
        if os.path.exists(temp):
            os.remove(temp)


def describe(data):
    print('Measured ABS codes LX LY RX RY', *data['axes'], '| signs', *data['signs'])
    print('Measured KEY codes', '  '.join('{} {}'.format(k, data['buttons'][k]) for k in BUTTONS))


def wait_for(prompt, read, seconds=.16):
    """Accept a single consistent observation for several successive polls."""
    print(prompt, flush=True)
    start = since = time.monotonic()
    report = start+4.
    last = None
    count = 0
    while time.monotonic()-start < 25.:
        value = read()
        now = time.monotonic()
        if value is None or value != last:
            last, since, count = value, now, 0
        count += 1
        if value is not None and count >= 5 and now-since >= seconds:
            return value
        if now >= report:
            owner = getattr(read, '__self__', None)
            if owner is not None and hasattr(owner, 'last'):
                values, down = owner.last
                print('  Still waiting | ABS', ' '.join('{}={}'.format(k, values[k]) for k in sorted(values)),
                      '| KEY', sorted(down), flush=True)
            report = now+5.
        time.sleep(.02)
    raise ValueError('Timed out at "{}". Use one control at a time. Hold until acknowledged.'.format(prompt))


class Learner:
    def __init__(self, dev, ec):
        self.dev, self.ec = dev, ec
        self.poll = select.poll()
        self.poll.register(dev.fd, select.POLLIN)
        self.sig = signature(dev, ec)
        self.spans = {k: hi-lo for k, lo, hi in self.sig['ranges']}
        self.live = LiveAxes(dev, self.sig['ranges'])
        self.events = {}
        self.extremes = {}

    def note(self, target, k, v):
        lo, hi = target.get(k, (v, v))
        target[k] = min(lo, v), max(hi, v)

    def report(self):
        for label, data in [('EV_ABS events', self.events), ('Live axis samples', self.extremes)]:
            print(label, '|', '  '.join('{}={}..{}'.format(k, *data[k]) for k in sorted(data))
                  or 'none')

    def sample(self):
        # Drain while learning so that verification begins with a clean queue.
        for _ in range(16):
            events = self.poll.poll(0)
            if not events:
                break
            need(not any(f & (select.POLLHUP | select.POLLERR | select.POLLNVAL)
                         for _, f in events), 'Controller disconnected.')
            try:
                for event in self.dev.read():
                    need(not (event.type == self.ec.EV_SYN and event.code == getattr(self.ec, 'SYN_DROPPED', 3)),
                         'Controller event queue overflow. Retry while connected.')
                    if event.type == self.ec.EV_ABS:
                        self.note(self.events, event.code, event.value)
            except BlockingIOError:
                break
        else:
            raise ValueError('Stale controller event queue.')
        # Re-query the kernel even while held. Events only occur on changes.
        values = {k: self.live.absinfo(k).value for k in self.spans}
        for k, v in values.items():
            self.note(self.extremes, k, v)
        self.last = values, set(self.dev.active_keys())
        return self.last

    def monitor(self):
        print('RAW   Move the left stick in a wide circle, then the right stick. No clicks.')
        print('10 seconds of live input. Mapping will stay unchanged.', flush=True)
        start = report = time.monotonic()
        while time.monotonic()-start < 10.:
            values, keys = self.sample()
            now = time.monotonic()
            if now >= report:
                print('{:4.1f}s  ABS'.format(now-start),
                      ' '.join('{}={}'.format(k, values[k]) for k in sorted(values)),
                      '| KEY', sorted(keys), flush=True)
                report = now+.25
            time.sleep(.015)
        self.report()

    def reference(self):
        print('Measuring rest. Leave sticks, triggers and buttons released.', flush=True)
        rows = []
        for _ in range(25):
            rows.append(self.sample())
            time.sleep(.02)
        self.base = rows[-1][1]
        need(all(keys == self.base for _, keys in rows), 'Button state changed at rest. Retry.')
        self.centers = {}
        raw = []
        for k, lo, hi in self.sig['ranges']:
            v = [a[k] for a, _ in rows]
            c = statistics.median(v)
            raw.append('{}={:g}'.format(k, c))
            if .30 <= (c-lo)/(hi-lo) <= .70 and max(v)-min(v) <= .06*(hi-lo):
                self.centers[k] = c
        print('Rest ABS', ' '.join(raw), '| KEY', sorted(self.base))
        need(len(self.centers) >= 4, 'Fewer than four centered axes. Move both sticks, release and retry.')
        if self.base:
            print('Codes already down at rest cannot be learned. Check that all controls are released.')

    def state(self):
        a, keys = self.sample()
        travel = {k: (a[k]-c)/self.spans[k] for k, c in self.centers.items()}
        return travel, keys

    def neutral(self):
        a, keys = self.state()
        if keys == self.base and max(abs(v) for v in a.values()) <= .06:
            return True

    def button(self):
        a, keys = self.state()
        extra = keys-self.base
        if self.base <= keys and len(extra) == 1 and max(abs(v) for v in a.values()) <= .06:
            return next(iter(extra))

    def excursion(self):
        a, keys = self.state()
        # Require a dominant movement, not a diagonal or a button press.
        k = max(a, key=lambda code: abs(a[code]))
        if keys == self.base and abs(a[k]) >= .27 and max(abs(v) for j, v in a.items() if j != k) < .15:
            return k, 1 if a[k] > 0 else -1

    def learn(self):
        self.reference()
        print('Tilt each stick sideways or up/down. Do not click it. Hold until CENTER.')
        axes, signs = [], []
        for label, stick, first, second in STICKS:
            prompt = 'MOVE   {} stick fully {} and hold.'
            k, sign = wait_for(prompt.format(stick, first), self.excursion)
            need(k not in axes, 'Repeated stick axis. Follow the named stick and direction.')
            wait_for('CENTER   Live ABS {} moved from {:g} to {}. Release both sticks.'.format(
                k, self.centers[k], self.last[0][k]), self.neutral)
            other = wait_for(prompt.format(stick, second), self.excursion)
            need(other == (k, -sign), 'Expected the same axis in the opposite direction. Retry.')
            axes.append(k)
            # Normalized sticks must be positive to the right and down.
            signs.append(sign if first == 'RIGHT' else -sign)
            wait_for('CENTER   {} recorded as ABS {}. Release both sticks.'.format(label, k), self.neutral)
        buttons = {}
        for name in BUTTONS:
            code = wait_for('HOLD   {} only.'.format(name), self.button)
            need(code not in buttons.values(), 'Repeated button. Check the printed prompt and retry.')
            buttons[name] = code
            wait_for('RELEASE   {} recorded as KEY {}.'.format(name, code), self.neutral)
        return validate(dict(schema=SCHEMA, device=self.sig, buttons=buttons, axes=axes,
                             centers=[self.centers[k] for k in axes], signs=signs), self.dev, self.ec)


def verify(dev, ec, data):
    """Exercise the very same input reader as imu_control13, independent of I2C."""
    from jetson12 import USBPad
    from loop12 import DEFAULT
    pad = USBPad(dev, ec, 'ABS_RX', 'ABS_RY', profile=data)
    need(getattr(pad, 'uses_live_axes', False), 'Install the updated jetson12.py with pad13.py.')
    keys = data['buttons']
    expected = {'X': (False, False, False), 'Circle': (False, False, True),
                'L1': (True, False, False), 'R1': (False, True, False)}

    def observe(name=None):
        p = pad.get()
        down = {s for s, k in keys.items() if k in pad.raw_keys}
        if max(math.hypot(p.lx, p.ly), abs(p.rx), abs(p.ry)) > DEFAULT.dead:
            return None
        if name is None:
            return True if not down and not any(p[4:]) else None
        if down == {name} and p[4:] == expected[name]:
            return True
        if down and down != {name}:
            raise ValueError('Expected {}, received {}. Repeat the mapping.'.format(name, sorted(down)))

    print('Reader check. Follow the new order. Circle is tested here without starting a walk.')
    wait_for('NEUTRAL   Center both sticks and release all buttons.', observe, .4)

    def movement(index, sign):
        p = pad.get()
        others = max(abs(v) for i, v in enumerate(p[:4]) if i != index)
        if not any(p[4:]) and keys['X'] not in pad.raw_keys and sign*p[index] >= .5 and others < .32:
            return True

    # Confirm that the walking preview sees signed motion and return to neutral.
    for index, sign, cue in ((1, -1, 'LEFT stick UP'), (2, 1, 'RIGHT stick RIGHT')):
        wait_for('TEST   Move the {} and hold.'.format(cue), lambda: movement(index, sign))
        wait_for('CENTER   Motion verified. Release both sticks.', observe, .22)
    for name in ('X', 'R1', 'L1', 'Circle'):
        wait_for('CHECK   Hold {} only.'.format(name), lambda: observe(name))
        wait_for('RELEASE   {} verified.'.format(name), observe, .22)
    p = pad.get()
    need(not any(p[4:]) and keys['X'] not in pad.raw_keys and
         max(math.hypot(p.lx, p.ly), abs(p.rx), abs(p.ry)) <= DEFAULT.dead,
         'Center both sticks and release all buttons.')
    print('Neutral LX LY RX RY', tuple(round(v, 3) for v in p[:4]), '| L1 False R1 False stop False')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--device', default='auto', help='auto or /dev/input/event2')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--check', action='store_true', help='Recheck the saved controls without saving')
    modes.add_argument('--raw', action='store_true', help='Monitor live input for 10 seconds without a profile')
    args = parser.parse_args(argv)
    print('Pad v2 | Live EVIOCGABS | Controller only. Keep servo power disconnected. Ctrl+C cancels.')
    try:
        if not args.raw:
            print('Move both sticks once, squeeze both triggers once, then let go of everything.')
            input('With all controls released, press Enter on the keyboard to begin. ')
        with ExitStack() as stack:
            node, dev, ec = discover(stack, args.device)
            print('Gamepad', node, dev.name)
            learner = Learner(dev, ec)
            if args.raw:
                learner.monitor()
                return 0
            try:
                data = load(dev, ec) if args.check else learner.learn()
            except ValueError:
                learner.report()
                raise
            describe(data)
            verify(dev, ec, data)
            if not args.check:
                save(data)
                print('Saved', PROFILE)
            print('PASS   Live motion and neutral verified. X does not stop. Circle stops. L1 and R1 verified.')
        return 0
    except (KeyboardInterrupt, EOFError):
        print('\nCancelled. Mapping unchanged.')
        return 130
    except (OSError, ValueError, KeyError, TypeError, AttributeError, ImportError, RuntimeError) as exc:
        print('Stopped.', exc)
        print('No mapping saved. Keep servo power disconnected.')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
