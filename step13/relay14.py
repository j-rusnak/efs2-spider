#!/usr/bin/env python3
"""Spider Robot, Step 14. Timed meter test for ONE non-latching relay.

Python 3.6+ on the Jetson Nano. Assumes a verified, GPIO-compatible driver
and a normally open contact. No direct coils, latching relays or auto-probing.
  python3 relay14.py                Show instructions. No hardware access.
  python3 relay14.py --check        Check platform/library with no pin setup.
  python3 relay14.py --live         Interactive. Requires confirmed wiring.
Optional --pin uses the physical position on the 40-pin header (BOARD).
--active is the level at the Jetson that closes the contact, including any
inverting driver. Without --live no pin is set up or driven.

Disconnect the loads, stop motion programs, and secure insulated meter leads
with all power off. Keep the cutoff accessible. A hardware bias must hold
the driver OFF during boot and after pin release. A crashed host, a stuck
contact, or a broken wire cannot be diagnosed or made safe by GPIO commands.
No I2C, PWM, servo control, automatic retry or voltage sensing.
"""
import argparse
import fcntl
from pathlib import Path
import select
import signal
import sys
import termios
import time
import warnings
from contextlib import contextmanager

HERE = Path(__file__).resolve().parent
STOPS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGTSTP, signal.SIGQUIT)


class Stop(Exception):
    """The test was cancelled or a precondition failed."""


@contextmanager
def exclusive():
    # Use the same lock as center14, zero14 and sequence14.
    with (HERE / '.center14.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Stop('Another Step 14 program is using the robot.')
        yield


@contextmanager
def stop_handlers():
    old = {}

    def request_stop(signum, frame):
        # Keep a second signal from interrupting the attempt to release.
        for s in STOPS:
            signal.signal(s, signal.SIG_IGN)
        raise Stop('Stop signal received.')

    try:
        for s in STOPS:
            old[s] = signal.signal(s, request_stop)
        yield
    finally:
        for s, handler in old.items():
            signal.signal(s, handler)


def timed_request(device, seconds, fd):
    # No console writes, blocking prompts or logging while asserted.
    # A terminal hangup or extra input is a reason to release immediately.
    try:
        if select.select([fd], [], [], 0)[0]:
            raise Stop('Pending input or closed terminal. No ON request sent.')
        end = time.monotonic() + seconds
        device.request(True)
        while True:
            left = end - time.monotonic()
            if left <= 0:
                break
            if select.select([fd], [], [], min(left, .05))[0]:
                raise Stop('Terminal input or session ended.')
    finally:
        try:
            device.request(False)
        except Exception as exc:
            raise Stop('OFF request failed. Disconnect power immediately. ' + str(exc))


# Physical header numbers from NVIDIA Jetson.GPIO JETSON_NANO_PIN_DEFS.
# Never use header power, ground, I2C, or console UART pins.
NANO_BOARD_PINS = (7, 11, 12, 13, 15, 16, 18, 19, 21, 22, 23, 24, 26,
                   29, 31, 32, 33, 35, 36, 37, 38, 40)


def get_driver():
    try:
        import Jetson.GPIO as gpio
    except Exception as exc:
        raise Stop('Jetson.GPIO unavailable. No pins configured. ' + str(exc))
    model = str(getattr(gpio, 'model', '')).upper()
    info = getattr(gpio, 'JETSON_INFO', {})
    board = str(info.get('TYPE', '')).upper()
    if model != 'JETSON_NANO' and board != 'JETSON NANO':
        raise Stop('Expected the original Jetson Nano. Detected {} {}.'.format(model, board))
    print('Jetson.GPIO {} | {}'.format(getattr(gpio, 'VERSION', '?'), model or board))
    return gpio


class Relay:
    def __init__(self, gpio, pin, active):
        if pin not in NANO_BOARD_PINS or active not in ('high', 'low'):
            raise Stop('Invalid physical pin or missing active level.')
        self.gpio, self.pin = gpio, pin
        self.on = gpio.HIGH if active == 'high' else gpio.LOW
        self.off = gpio.LOW if active == 'high' else gpio.HIGH

    def request(self, enabled):
        self.gpio.output(self.pin, self.on if enabled else self.off)

    @contextmanager
    def configured(self):
        g = self.gpio
        g.setmode(g.BOARD)
        with warnings.catch_warnings():
            warnings.simplefilter('error')
            # Treat any in-use warning as a stop, never take over another output.
            g.setup(self.pin, g.OUT, initial=self.off)
        try:
            yield
        finally:
            try:
                self.request(False)
            finally:
                g.cleanup(self.pin)


def options(argv):
    p = argparse.ArgumentParser(description='Step 14 | Jetson Nano relay meter test',
                                allow_abbrev=False)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--live', action='store_true', help='Prompt before one timed relay request')
    mode.add_argument('--check', action='store_true', help='Identify GPIO library, no pin setup')
    p.add_argument('--pin', type=int, choices=NANO_BOARD_PINS, metavar='BOARD',
                   help='Confirmed physical Jetson header pin number')
    p.add_argument('--active', type=str.lower, choices=('low', 'high'),
                   help='Confirmed level at the Jetson for relay ON')
    p.add_argument('--seconds', type=int, choices=range(1, 21), default=10,
                   metavar='1..20', help='Timed ON request, default 10 s')
    return p.parse_args(argv)


def ask(prompt):
    answer = input(prompt).strip()
    if answer.lower() in ('', 'q', 'quit'):
        raise Stop('Cancelled.')
    return answer


def live(args, gpio):
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise Stop('Use an interactive terminal on the Jetson or SSH.')
    if not termios.tcgetattr(sys.stdin.fileno())[3] & termios.ICANON:
        raise Stop('Use a normal terminal in line mode.')
    print('Only for a non-latching, normally open, 3.3 V logic-compatible driver.')
    print('Never drive a relay coil directly. Do not put 5 V or 6 V on GPIO.')
    print('Confirm a hardware OFF bias when GPIO floats. Never guess the pin or level.')
    print('Keep the PCA power leads or all servo loads disconnected. Stop other controls.')
    print('Any uncertainty? Type q or press Enter to leave without configuring a pin.')
    pin, level = args.pin, args.active
    if pin is None:
        pin = int(ask('Relay control wire, physical Jetson header pin number > '))
    if pin not in NANO_BOARD_PINS:
        raise Stop('Unsupported physical header pin. Check the control wiring.')
    if level is None:
        level = ask('Verified Jetson level that activates the relay (high/low) > ').lower()
    relay = Relay(gpio, pin, level)
    print('BOARD {} | ON {} | OFF {} | {} s'.format(
        pin, level.upper(), 'LOW' if level == 'high' else 'HIGH', args.seconds))
    print('Meter connections must be secured with power off. Exit if you need to move them.')
    print('For switched +6 V on COM, use DC volts, black on buck OUT- and red on NO.')
    print('Power the driver per its rating. Keep the manual cutoff in reach.')
    phrase = 'ISOLATED {}'.format(pin)
    if ask('Confirm isolated loads and verified wiring. Type ' + phrase + ' > ') != phrase:
        raise Stop('Confirmation did not match. No pin configured.')
    with exclusive(), stop_handlers():
        with relay.configured():
            print('OFF requested. Stop if the output already reads 6 V.')
            print('During ON, expect roughly the COM voltage at NO. Note the reading.')
            if ask('Type GO to request ON for {} s. Enter or Ctrl+C stops > '.format(
                    args.seconds)) != 'GO':
                raise Stop('Cancelled before ON.')
            print('Requesting ON now. Read the meter. Press Enter to end early.', flush=True)
            timed_request(relay, args.seconds, sys.stdin.fileno())
    print('OFF requested, GPIO released. Check that the output voltage dropped.')
    print('An unloaded NO terminal can float. A voltage reading does not prove current capacity.')
    print('Cut power before changing connections. No contact or voltage feedback.')


def main(argv=None):
    args = options(argv)
    if not args.live and not args.check:
        print(__doc__)
        if args.pin is not None or args.active is not None:
            print('Preview | pin {} | active {} | {} s | no hardware'.format(
                args.pin or 'unknown', args.active or 'unknown', args.seconds))
        return 0
    try:
        gpio = get_driver()
        if args.check:
            print('Library check only. No pin setup. Control wiring and voltage unknown.')
        else:
            live(args, gpio)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        detail = str(exc) or type(exc).__name__
        print('Stopped. ' + detail, file=sys.stderr)
        if args.live:
            print('Cut power and verify the output. No automatic restart.', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
