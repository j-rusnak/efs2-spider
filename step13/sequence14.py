#!/usr/bin/env python3
"""Spider Robot | one pass at 307 ticks on the Step 14 pinout. Python 3.6+.

  python3 sequence14.py                         print the plan, no devices
  python3 sequence14.py --practice              Bluetooth only, no I2C writes
  python3 sequence14.py --live                  one pass through all 18 joints
  python3 sequence14.py --live RM.k LM.k RM.a   only these joints, in this order

Place beside center14.py and Bluetooth zero14.py in ~/spider_robot/step13.
Live mode requires prepared PCA9685s and the saved pinout and Bluetooth map.
No sweeps, trimming, frequency changes, automatic restarts or calibration saves.
The selected servo may jump to 307, even if it was centered by a tester.
Support the chassis and links independently. Verify clearance for every joint,
the servo supply and the physical cutoff. A fresh L1 press enables the required
board(s) once per pass. Both relays are commanded LOW on completion or stop.
Removing PWM does not disconnect power. Some digital servos can keep holding.
A hung Jetson or I2C bus can leave PWM active. Use the physical power cutoff.
"""
import argparse
import fcntl
import os
import select
import signal
import sys
import termios
import time
from contextlib import ExitStack

import center14 as c


TICKS = 307
ON = 1.0
GAP = 1.5
POLL = 0.012
ORDER = tuple(leg + '.' + axis for leg in ('RM', 'LM', 'RF', 'LF', 'RR', 'LR')
              for axis in 'kah')
NAMES = {'RM': 'right middle', 'LM': 'left middle', 'RF': 'right front',
         'LF': 'left front', 'RR': 'right rear', 'LR': 'left rear',
         'k': 'knee', 'a': 'ankle', 'h': 'hip'}
STOPS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGTSTP)


def plan(joints):
    # Check the physical layout independently of the shared module and JSON.
    expected = {}
    for i, leg in enumerate(('LF', 'RF', 'LM', 'RM', 'LR', 'RR'), 1):
        expected[leg + '.k'] = (0x40, i)
        expected[leg + '.a'] = (0x41, i)
        expected[leg + '.h'] = (0x41, i + 6)
    c.need(c.PINS == expected and c.BOARDS == (0x40, 0x41) and c.P == 121 and
           set(ORDER) == set(expected), 'Step 14 pinout or prescale mismatch.')
    seq = tuple(joints) or ORDER
    c.need(len(set(seq)) == len(seq), 'Specify each joint at most once.')
    c.need(all(j in expected for j in seq), 'Use joint names like RM.k, LM.a or LF.h.')
    return seq


def label(i, n, j):
    leg, axis = j.split('.')
    return '{:02d}/{:02d}  {:17}  {} {}'.format(i, n, c.label(j), NAMES[leg], NAMES[axis])


class Guard:
    """No input or console operation may advance the run after a stop."""
    def __init__(self, pad, terminal):
        self.pad, self.terminal = pad, terminal
        self.l1 = pad.profile['buttons']['L1']
        self.x = pad.profile['buttons']['X']
        self.last = None
        self.supply = None

    def poll(self, running=True, active=False):
        start = time.monotonic()
        if active:
            c.need(start - self.last < .040, 'Active controller poll gap reached 40 ms.')
        self.last = start
        c.need(not select.select([self.terminal], [], [], 0)[0], 'Terminal stop or closed session.')
        s = self.pad.get()
        c.need(time.monotonic() - start < .020, 'Slow controller read.')
        c.need(not s.stop, 'Circle stop.')
        c.need(not s.pose, 'R1 stop.')
        centered = max(map(abs, s[:4])) < .15
        keys = self.pad.raw_keys
        if running:
            c.need(s.hold and self.l1 in keys, 'L1 released. Sequence ended.')
            c.need(centered and keys <= {self.l1, self.x}, 'Unexpected control input.')
            if self.supply is not None:
                self.supply.beat()
        return centered, s.hold, keys

    def arm(self):
        self.pad.begin()
        deadline = time.monotonic() + 45.
        rest = None
        ready = False
        while time.monotonic() < deadline:
            centered, held, keys = self.poll(running=False)
            if centered and not held and not keys:
                if rest is None:
                    rest = self.last
                if not ready and self.last - rest >= .35:
                    c.say('READY | Hold L1 with centered sticks for the entire pass.')
                    ready = True
            elif ready and centered and held and keys == {self.l1}:
                return
            else:
                if ready:
                    c.say('Release everything and wait for READY again.')
                ready, rest = False, None
            time.sleep(POLL)
        raise ValueError('Timed out waiting for a fresh L1 press.')

    def gap(self):
        # Poll throughout the gap. In activity mode require a fresh physical
        # X press before a different servo can start, even if the sticks drift.
        start = time.monotonic()
        released = self.x not in self.pad.raw_keys
        confirmed = self.pad.fd is not None
        while time.monotonic() - start < GAP:
            _, _, keys = self.poll()
            if self.x not in keys:
                released = True
            elif released:
                confirmed = True
            time.sleep(POLL)
        c.need(confirmed, 'No fresh X tap during the gap. Stopped before next joint.')


def pulse(bus, guard, joint, last=False):
    # All console output happens with PWM off. No blocking prompt while active.
    if bus is not None:
        c.verify(bus, report=False)
    out = c.Output(bus, joint, TICKS, TICKS, TICKS)
    registers = (0, 0, TICKS & 255, TICKS >> 8)
    offset = 0
    guard.poll()
    completed = False
    try:
        if guard.supply is not None:
            guard.supply.check(out.a)
        out.set(TICKS)  # same 4-byte write and readback as zero14
        end = time.monotonic() + ON
        while True:
            guard.poll(active=True)
            remain = end - time.monotonic()
            if remain <= 0:
                break
            out.audit()
            if bus is not None:
                # Sample one target register per poll as well as one unused
                # channel. Catch a reset or a competing writer during the hold.
                reg = 6 + 4 * out.ch + offset
                c.need(bus.read_byte_data(out.a, reg) == registers[offset],
                       joint + ' command changed during the hold. Check board power and other programs.')
                offset = (offset + 1) % 4
            c.need(time.monotonic() - guard.last < .020, 'Slow I2C audit.')
            time.sleep(min(POLL, remain))
        completed = True
    finally:
        # Defer a second stop signal until both FULL_OFF writes and readback.
        old = signal.pthread_sigmask(signal.SIG_BLOCK, STOPS)
        try:
            try:
                if guard.supply is not None and (last or not completed):
                    guard.supply.off()
            finally:
                out.close()
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, old)


def run(args, seq, done):
    import zero14 as z
    c.need(hasattr(z, 'BluetoothPad'), 'Install the Bluetooth version of zero14.py.')
    c.need(sys.stdin.isatty() and sys.stdout.isatty(), 'Run in an attended SSH terminal.')
    fd = sys.stdin.fileno()
    c.need(termios.tcgetattr(fd)[3] & termios.ICANON, 'Use normal terminal line mode.')
    with ExitStack() as stack:
        for sig in STOPS:
            stack.callback(signal.signal, sig, signal.signal(sig, c.stop_signal))
        lock = stack.enter_context(open(str(c.HERE / '.center14.lock'), 'a'))
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        bus = None
        if args.live:
            c.say('LIVE SETUP | Leave servo V+ OFF. Stop all other servo software.')
            c.say('Verify supply and cutoff. Support the body and limbs. Keep hands clear.')
            c.say('Every joint must be near tester center with clearance for a jump to 307.')
            c.need(os.path.lexists(str(c.MAP)), 'First run center14.py prepare --relays-off with V+ verified off.')
            data = c.read_map()
        else:
            c.say('PRACTICE | Leave servo power off. Bluetooth only. No I2C or PWM.')
        pad = z.BluetoothPad(stack, args.device)
        guard = Guard(pad, fd)
        if args.live:
            bus = stack.enter_context(c.hardware())
            guard.supply = c.supply(stack, bus, seq)
            c.verify(bus)
            c.need(input('With V+ OFF and clearance verified, type "arm 307" > ').strip()
                   == 'arm 307', 'Cancelled before power-up.')
            c.verify(bus, report=False)
            pad.begin()
            c.say('32/32 FULL_OFF. After READY, L1 powers the selected boards for the whole pass.')
            c.need(input('When clear, press Enter. Type q to cancel > ').strip() == '', 'Cancelled.')
            c.need(c.read_map() == data, 'Pinout changed during setup.')
            c.verify(bus, report=False)
        c.say('Release all controls. After READY, hold L1. Release to stop.')
        c.say('Circle, R1, Ctrl+C or Enter also stops. No automatic resume.')
        if pad.fd is None:
            c.say('PAD ACTIVITY MODE | While holding L1, tap X once per second, including gaps.')
        termios.tcflush(fd, termios.TCIFLUSH)
        for i, joint in enumerate(seq, 1):
            c.say('WATCH' if args.live else 'SIMULATE', label(i, len(seq), joint))
            if i == 1:
                guard.arm()
                if guard.supply is not None:
                    c.verify(bus, report=False)
                    guard.supply.enable(guard.poll, time)
                    c.say('HIGH requested on BOARD', ', '.join(map(str, guard.supply.pins)),
                          '| Relays stay on through PWM gaps while L1 is held.')
            else:
                guard.gap()
            pulse(bus, guard, joint, last=(i == len(seq)))
            done.append(joint)
            c.say('  {} | 307 read back | 32/32 FULL_OFF'.format(joint) if args.live
                  else '  {} | rehearsal only'.format(joint))
        if args.live:
            c.say('Complete. Both relays commanded LOW. Release L1 and check V+ is off.')
            c.say('Readback verifies programmed counts only. Check physical motion separately.')
        else:
            c.say('Practice complete. Release L1. No PWM sent.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--practice', action='store_true', help='Rehearse over Bluetooth without I2C.')
    mode.add_argument('--live', action='store_true', help='Enable one output at a time with Bluetooth L1.')
    parser.add_argument('--device', default='auto', help='Bluetooth event device, default auto.')
    parser.add_argument('joints', nargs='*', help='Optional subset in test order. Default all 18.')
    args = parser.parse_args(argv)
    done = []
    try:
        seq = plan(args.joints)
        c.say('307 ticks only | {:.1f} s per joint | {:.1f} s PWM off between joints'.format(ON, GAP))
        c.say('Order:', ' '.join(seq))
        if not (args.live or args.practice):
            for i, joint in enumerate(seq, 1):
                c.say(label(i, len(seq), joint))
            c.say('Plan only. No devices opened. Calibration unchanged.')
        else:
            run(args, seq, done)
            c.say('Completed {}/{} | calibration unchanged.'.format(len(done), len(seq)))
        return 0
    except (KeyboardInterrupt, EOFError, OSError, ValueError, RuntimeError, TypeError,
            KeyError, IndexError, ImportError, AttributeError, termios.error) as exc:
        if args.live:
            print('CUT SERVO POWER NOW. Keep the robot supported.', file=sys.stderr)
        print('Stopped.', str(exc) or 'Interrupted.', file=sys.stderr)
        print('Completed joints:', ' '.join(done) or 'none', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
