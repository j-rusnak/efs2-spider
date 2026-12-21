#!/usr/bin/env python3
"""Step 14 v4. Bluetooth DualSense trim for one supported Spider Robot joint.

  python3 zero14.py                       show the 18 zero records, offline
  python3 zero14.py --check-input         test setup delays, no I2C or PWM
  python3 zero14.py RM.k                  keyboard practice only, no devices
  python3 zero14.py RM.k --practice       Bluetooth gamepad, no PWM or I2C
  python3 zero14.py RM.k --live           Bluetooth L1 and one selected servo
  python3 zero14.py RM.k --live --usb     explicit wired compatibility mode
  python3 zero14.py RM.k --live --at N    only for a previously verified count

Requires center14.py, the Step 13 files and the saved map for that connection.
Bluetooth uses wireless13.py and ps5_map13_bt.json, with no USB fallback.
Only --live can send pulses. Fresh L1 powers the selected board via its relay.
Before READY, resync queued setup events after the two terminal prompts.
Once polling starts an input fault ends the run. Never resume after a stop.
Never use this tool to search for mechanical stops. All servos on that board
receive power. Only one gets PWM. Independent support and a physical
servo power cutoff are essential. A hung process or bus can leave pulses on.
"""
import argparse
from contextlib import ExitStack
import fcntl
import os
import select
import signal
import sys
import termios
import time

import center14 as c

LOW, HIGH = 280, 335   # software backstops, NOT measured travel
ORDER = [leg+'.'+axis for leg in ('RM','LM','RF','LF','RR','LR') for axis in 'kah']
ZERO = {
    'k': 'With the chassis level, the line from knee pivot K to ankle pivot A is horizontal, outward.',
    'a': 'In side view A to EE is perpendicular to K to A on the downward branch. '
         'The foot is directly under A only when the knee is at zero.',
    'h': 'Use the outward design axis of this hip mount, viewed from above.'
}


def ticks_for(joint, data, args):
    row = data['joints'][joint]
    first = args.at
    if first is not None:
        how = 'operator-specified start'
    elif row['zero_ticks'] is not None:
        first = row['zero_ticks']
        how = 'saved zero for this joint'
    else:
        first = c.NEUTRAL
        how = 'nominal 1500 us estimate, not measured'
    low, high = args.window or (LOW, HIGH)
    c.need(LOW <= low <= first <= high <= HIGH and low < high,
           'Check the start and bounds. Software backstops are 280..335 ticks.')
    return first, low, high, how


def offline(joint, first, low, high):
    c.say('PRACTICE. No I2C or controller, no movement, no save.')
    out = c.Output(None, joint, first, low, high)
    out.set(first)
    while True:
        cmd = input('{}   {} ticks   [+ / - / q] > '.format(joint, out.previous)).strip()
        if cmd in ('q', 'Q', ''):
            return
        if cmd not in ('+', '-'):
            c.say('One + or - followed by Enter.')
            continue
        n = out.previous + (1 if cmd == '+' else -1)
        if low <= n <= high:
            out.set(n)
        else:
            c.say('Software bound. No change.')


# hidraw reports can continue when a held button generates no new evdev events.
# Bound the age of evidence of actual input. Reading a cached L1 state on every
# poll, or typing over SSH, must never keep the radio watchdog alive.
REPORT_GAP = .20
CHANGE_GAP = 1.50


class BluetoothPad:
    """Use Step 13's Bluetooth-only selection, profile and stop-event latching."""
    def __init__(self, stack, device):
        import wireless13 as bt
        node, dev, ec = bt.find_pad(stack, device)
        c.need(dev.info.bustype == bt.BT, 'Expected a Bluetooth DualSense.')
        self.reader = bt.reader(node, dev, ec)
        self.reader.latch_pose = True
        self.profile = p = self.reader.profile
        c.need(p['device']['ids'][0] == bt.BT and p['axes'] == [0, 1, 2, 5] and
               p['signs'] == [1, 1, 1, 1] and
               all(p['buttons'][name] == code for name, code in
                   [('Circle', 306), ('X', 305), ('L1', 308), ('R1', 309)]),
               'The Bluetooth mapping differs from the tested layout. Check wireless13.py --check.')
        self.raw_keys = set()
        self.last_state = self.last_change = self.last_report = None
        self.polling = False
        self._dev, self._ec = dev, ec
        self._stops = {p['buttons']['Circle'], p['buttons']['R1']}
        self.fd = bt.raw_monitor(stack, node)
        c.say('Bluetooth only | Step 14 v4 | ps5_map13_bt.json | no automatic reconnect')
        if self.fd is not None:
            self.probe()
        if self.fd is None:
            c.say('PAD ACTIVITY MODE | No continuous report stream verified.')
            c.say('While holding L1 with the stick still, tap X once per second.')
            c.say('1.5 s without a change stops the session. Keyboard steps require a recent pad change.')

    def drain(self):
        # open(O_NONBLOCK) on the matched read-only hidraw descriptor.
        count = 0
        for _ in range(128):
            try:
                report = os.read(self.fd, 512)
            except BlockingIOError:
                return count
            c.need(report, 'Bluetooth input stream closed.')
            count += 1
        raise ValueError('Bluetooth report queue overloaded.')

    def _setup_events(self):
        """Consume the setup backlog only. Never recover an in-run overflow.

        A blocking terminal prompt can be much longer than the evdev queue.
        On SYN_DROPPED skip through SYN_REPORT, then read current controls via
        the mapped reader's EVIOCGABS and EVIOCGKEY before testing neutral.
        No queued button or stick movement is used as an enable command.
        """
        c.need(not self.polling, 'Cannot resync after controller polling has started.')
        ec = self._ec
        dropped = getattr(ec, 'SYN_DROPPED', 3)
        report = getattr(ec, 'SYN_REPORT', 0)
        skipping = False
        losses = 0
        deadline = time.monotonic() + .15
        for _ in range(128):
            if time.monotonic() >= deadline:
                break
            flags = self.reader.poll.poll(0)
            c.need(not any(bits & (select.POLLHUP | select.POLLERR | select.POLLNVAL)
                           for _, bits in flags), 'Gamepad disconnected during setup.')
            if not flags:
                if not skipping:
                    return losses
                time.sleep(.002)
                continue
            try:
                for event in self._dev.read():
                    if event.type == ec.EV_SYN:
                        if event.code == dropped:
                            skipping = True
                            losses += 1
                        elif event.code == report:
                            skipping = False
                    elif not skipping and event.type == ec.EV_KEY and event.value:
                        c.need(event.code not in self._stops, 'Circle or R1 stop during setup.')
            except BlockingIOError:
                continue
        raise ValueError('Controller did not resync during setup. Leave servo power off.')

    def probe(self):
        # Discard old reports and verify several separate reads at rest.
        self.drain()
        started = previous = time.monotonic()
        reads = 0
        worst = 0.
        while time.monotonic()-started < .65:
            time.sleep(.015)
            self._setup_events()
            if self.drain():
                now = time.monotonic()
                reads += 1
                worst = max(worst, now-previous)
                previous = now
        worst = max(worst, time.monotonic()-previous)
        if not reads:
            self.fd = None
            return
        c.need(reads >= 5 and worst < REPORT_GAP,
               'Irregular Bluetooth reports. Check the controller link before enabling.')
        c.say('REPORT MODE | 200 ms without Bluetooth reports stops the session.')

    def begin(self):
        # Called with PWM off after each keyboard prompt, never between joints.
        c.need(not self.polling, 'Cannot restart the controller after polling begins.')
        if self.fd is not None:
            self.drain()
            start = time.monotonic()
            while not self.drain():
                c.need(time.monotonic()-start < REPORT_GAP, 'No fresh Bluetooth reports.')
                time.sleep(.005)
            self.last_report = time.monotonic()
        losses = self._setup_events()
        s = self.reader.get()
        c.need(not (s.stop or s.pose), 'Release Circle and R1 before starting.')
        self.raw_keys = set(self.reader.raw_keys)
        self.last_state = (s, frozenset(self.raw_keys))
        self.last_change = time.monotonic()
        if losses:
            c.say('Setup input resynced. Keep all controls released.')

    def get(self):
        # From the first neutral poll onward use the original strict stop path.
        self.polling = True
        now = time.monotonic()
        if self.fd is not None:
            c.need(now-self.last_report < REPORT_GAP, 'Bluetooth reports stopped. No resume.')
            if self.drain():
                self.last_report = now
        s = self.reader.get()
        self.raw_keys = self.reader.raw_keys
        state = (s, frozenset(self.raw_keys))
        if self.fd is None and self.last_state[0].hold:
            c.need(now-self.last_change < CHANGE_GAP,
                   'Bluetooth pad inactive for 1.5 s. Session stopped without saving.')
        if state != self.last_state:
            self.last_change = now
        self.last_state = state
        return s

    def keyboard_ok(self):
        return self.fd is not None or time.monotonic()-self.last_change < .35


def get_pad(stack, args):
    if args.usb:
        return c.get_pad(stack, args.device, live=True)
    return BluetoothPad(stack, args.device)


def check_input(device):
    """Reproduce both human-length pauses without opening an I2C device."""
    c.say('Bluetooth setup check | Leave servo V+ off. No I2C or PWM.')
    c.say('Leave both sticks and all buttons released throughout.')
    with ExitStack() as stack:
        pad = BluetoothPad(stack, device)
        for index in (1, 2):
            c.say('Simulating setup pause {}/2 for 3 seconds...'.format(index))
            time.sleep(3.)
            pad.begin()
        end = time.monotonic() + .5
        while time.monotonic() < end:
            s = pad.get()
            c.need(not (s.stop or s.pose or s.hold or pad.raw_keys) and max(map(abs, s[:4])) < .15,
                   'Release all controls and rerun the input check.')
            time.sleep(.012)
    c.say('PASS | Both setup pauses and fresh neutral input verified. No PWM.')


class TerminalPad:
    """An entered line is one tap. Only the selected physical pad can enable output."""
    def __init__(self, pad, fd):
        self.pad = pad
        self.fd = fd
        self.profile = pad.profile
        self.raw_keys = set()

    def get(self):
        s = self.pad.get()
        self.raw_keys = self.pad.raw_keys
        if s.stop or s.pose:
            return s
        if not select.select([self.fd], [], [], 0)[0]:
            return s
        line = os.read(self.fd, 1024)
        if not line or line.strip().lower() == b'q':
            raise ValueError('Terminal stop. No center saved.')
        # Ignore no-op lines. Refuse pastes, bursts and conflicting stick commands.
        if line == b'\n':
            return s
        if line not in (b'+\n', b'-\n'):
            raise ValueError('Enter exactly + or - per line. Stopped without saving.')
        c.need(not select.select([self.fd], [], [], 0)[0], 'Queued input. Stopped without saving.')
        c.need(s.hold and max(map(abs, s[:4])) < .15, 'Use a centered pad and hold L1 for keyboard taps.')
        if isinstance(self.pad, BluetoothPad) and not self.pad.keyboard_ok():
            c.say('Step ignored. Use the stick or tap X immediately before Enter.')
            return s
        return s._replace(lx=1. if line == b'+\n' else -1.)


def session(pad, bus, joint, first, low, high, fd):
    out = c.Output(bus, joint, first, low, high)
    try:
        if isinstance(pad, BluetoothPad):
            pad.begin()
        # Inherit the release-to-arm check, physical L1/Circle, poll deadline,
        # one-tick cadence, timeout, readback and unused-channel audit.
        return c.run_pad(TerminalPad(pad, fd), out)
    finally:
        out.close()


def store_zero(data, joint, ticks):
    latest = c.read_map()
    c.need(latest == data, 'Pinout changed during this run. No center saved.')
    c.need(type(ticks) is int and LOW <= ticks <= HIGH, 'Invalid final count.')
    latest['joints'][joint].update(zero_ticks=ticks, prescale=c.P)
    c.write_map(latest)
    c.say('Saved', c.label(joint), 'at', ticks, 'ticks, PRE_SCALE', c.P)
    todo = [key for key in ORDER if latest['joints'][key]['zero_ticks'] is None]
    c.say('Centers recorded: {}/18.'.format(18-len(todo)),
          'Next suggested joint: '+todo[0] if todo else 'Zeros complete. Limits still need measurements.')


def practice(joint, first, low, high, args):
    c.say('CONTROLLER PRACTICE. Servo power off. No I2C, PWM or calibration writes.')
    c.need(sys.stdin.isatty(), 'Use an interactive terminal for controller practice.')
    fd = sys.stdin.fileno()
    c.need(termios.tcgetattr(fd)[3] & termios.ICANON, 'Use normal line input with Enter.')
    with ExitStack() as stack:
        pad = get_pad(stack, args)
        c.say('After READY, hold L1. Tap the left stick. Release L1 to finish or Circle to cancel.')
        termios.tcflush(fd, termios.TCIFLUSH)
        final = session(pad, None, joint, first, low, high, fd)
    c.say('Practice complete. L1 released at', final, 'ticks. No PWM or save.')


def live(data, joint, first, low, high, args):
    c.need(sys.stdin.isatty() and sys.stdout.isatty(), 'Live mode requires an attended terminal.')
    fd = sys.stdin.fileno()
    c.need(termios.tcgetattr(fd)[3] & termios.ICANON, 'Use normal line input with Enter.')
    c.say('LIVE SETUP. Leave servo V+ OFF. Stop other servo programs.')
    c.say('Support chassis and limbs independently, keep feet clear and hands away.')
    c.say('Check the supply, wiring, physical cutoff and clearance on both sides of neutral.')
    c.say('After READY, L1 powers the selected board, then commands', first, 'ticks. No shaft feedback.')
    c.say('Proceed only if the horn was indexed at tester center or the start is verified,')
    c.say('the joint is near that same pose and the first movement has safe clearance.')
    c.say('If unsure, quit. Mechanical limits can occur before the software bounds.')
    with ExitStack() as stack:
        pad = get_pad(stack, args)
        bus = stack.enter_context(c.hardware())
        c.supply(stack, bus, [joint])
        c.verify(bus)
        token = 'arm {} {}'.format(joint, first)
        c.need(input('Confirm setup with "'+token+'" or Enter to cancel > ').strip() == token,
               'Cancelled before enabling.')
        c.verify(bus, report=False)
        if isinstance(pad, BluetoothPad):
            # The radio may have gone away during the setup prompt. Recheck
            # before requesting power, and again before waiting for L1.
            pad.begin()
        c.say('All 32 outputs FULL_OFF. Relays remain LOW until a fresh L1 press.')
        c.need(input('When clear, press Enter. Type q to abort > ').strip() == '', 'Cancelled.')
        c.need(c.read_map() == data, 'Pinout changed during setup.')
        c.verify(bus, report=False)
        c.say('Hold L1 only after READY. Wait for Holding and verify the correct joint before stepping.')
        c.say('Type + then Enter or - then Enter, or tap the left stick. One at a time.')
        c.say('Release L1 to finish. Circle, Ctrl+C or q then Enter cancels. Timeout 60 seconds.')
        termios.tcflush(fd, termios.TCIFLUSH)
        final = session(pad, bus, joint, first, low, high, fd)
    c.say('L1 released. FULL_OFF verified. Both relays commanded LOW. Verify V+ is off.')
    c.say(c.label(joint), 'last command', final, 'ticks. No automatic save.')
    c.say('Save only if the target joint held drawing zero BEFORE release.')
    old = data['joints'][joint]['zero_ticks']
    if old is not None:
        c.say('Previous saved zero', old, 'ticks.')
    termios.tcflush(fd, termios.TCIFLUSH)
    token = 'save {} {}'.format(joint, final)
    if input('With V+ OFF type "'+token+'" or Enter to discard > ').strip() == token:
        store_zero(data, joint, final)
    else:
        c.say('No change.')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('joint', choices=ORDER, nargs='?')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--live', action='store_true', help='Attended powered trim with L1 and terminal confirmation.')
    mode.add_argument('--practice', action='store_true', help='Controller session with no board access or saving.')
    mode.add_argument('--check-input', action='store_true', help='Rehearse the two Bluetooth setup delays with servo power off.')
    p.add_argument('--usb', action='store_true', help='Explicitly select a wired controller instead of Bluetooth.')
    p.add_argument('--at', type=int, help='Previously verified starting count for this joint at prescale 121.')
    p.add_argument('--window', nargs=2, type=int, metavar=('LO','HI'), help='Optional narrower software bounds.')
    p.add_argument('--device', default='auto', help='DualSense event path, default auto.')
    args = p.parse_args(argv)
    if args.usb and not (args.live or args.practice):
        p.error('--usb needs --practice or --live.')
    if args.check_input and args.joint:
        p.error('Use --check-input without a joint name.')
    if not args.joint and (args.live or args.practice or args.at is not None or args.window):
        p.error('Name exactly one joint, e.g. RM.k')
    try:
        with ExitStack() as stack:
            if args.live or args.practice or args.check_input:
                for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGTSTP):
                    stack.callback(signal.signal, sig, signal.signal(sig, c.stop_signal))
                lock = stack.enter_context(open(str(c.HERE/'.center14.lock'), 'a'))
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if args.check_input:
                check_input(args.device)
                return 0
            exists = os.path.lexists(str(c.MAP))
            c.need(exists or not args.live, 'First run center14.py prepare --relays-off with V+ verified off.')
            data = c.read_map() if exists else c.validate(c.blank())
            if not args.joint:
                c.show_map(data)
                c.say('Offline. No hardware access.')
                return 0
            j = args.joint
            first, low, high, how = ticks_for(j, data, args)
            c.say(c.label(j), '| start', first, '('+how+') | bounds', low, high)
            c.say('Drawing zero.', ZERO[j[-1]])
            if args.live:
                live(data, j, first, low, high, args)
            elif args.practice:
                practice(j, first, low, high, args)
            else:
                offline(j, first, low, high)
        return 0
    except (KeyboardInterrupt, EOFError, OSError, ValueError, RuntimeError,
            TypeError, KeyError, IndexError, ImportError, AttributeError, termios.error) as exc:
        if args.live:
            print('SWITCH SERVO POWER OFF. Keep the robot supported.', file=sys.stderr)
        print('Stopped.', str(exc) or 'Interrupted.', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
