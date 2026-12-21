#!/usr/bin/env python3
"""Step 14 | Two active-HIGH relays on a Jetson Nano. Python 3.6+.

  python3 relay_pair14.py              Print this guide, no devices
  python3 relay_pair14.py --check      Read both PCAs, no GPIO setup or PWM writes
  python3 relay_pair14.py --live 24    Request HIGH on physical 24 only
  python3 relay_pair14.py --live 11    Request HIGH on physical 11 only
  Add --other to watch the opposite V+ rail for unwanted power.

Use only when BOTH drivers are verified active HIGH at the Jetson. Physical
BOARD numbers, no BCM conversion. Both LOW first. One HIGH for 5 s. Both LOW
before release. No pin discovery, retries, PWM or motion commands.

Live testing is conditional on a verified 3.3 V interface, safe OFF bias on
both inputs during boot and release, known trigger levels, safe current paths,
and a reachable power cutoff. Never connect 5 V or 6 V to a GPIO. A coupled
V+ rail may power every servo from one contact. Check this before live use.
Secure the body and all legs. Attach insulated DC meter leads with power off.
For normal tests, use black at buck OUT- and red at the chosen NO, expecting
about +6 V while ON. With --other, check the opposite V+ to GND stays at 0 V.

The GPIO request cannot verify voltage, contacts or servo motion. A process
freeze, floating line, stuck contact or loss of power can defeat cleanup.
Stop other controllers. Keep hands clear and cut power if anything moves.
"""
import argparse
from contextlib import contextmanager
import fcntl
from pathlib import Path
import select
import signal
import sys
import termios
import time
import warnings

HERE = Path(__file__).resolve().parent
PINS = (11, 24)  # Physical BOARD only. 24 -> 0x40 knees, 11 -> 0x41 hips and ankles.
PCAS = (0x40, 0x41)
STOPS = (signal.SIGINT, signal.SIGHUP, signal.SIGTERM, signal.SIGTSTP, signal.SIGQUIT)


class Stop(ValueError):
    pass


def say(*items):
    print(*items, flush=True)


def need(test, message):
    if not test:
        raise Stop(message)


@contextmanager
def stop_handlers():
    old = {}

    def cancel(signum, frame):
        for s in STOPS:
            signal.signal(s, signal.SIG_IGN)
        raise Stop('Stop signal received.')

    try:
        for s in STOPS:
            old[s] = signal.signal(s, cancel)
        yield
    finally:
        for s, handler in old.items():
            signal.signal(s, handler)


@contextmanager
def hardware():
    # Same two advisory locks as center14.py and the other Step 14 tools.
    try:
        from smbus2 import SMBus
    except ImportError:
        from smbus import SMBus
    with (HERE / '.center14.lock').open('a') as session, \
            open('/dev/i2c-1', 'rb', buffering=0) as adapter:
        try:
            for f in (session, adapter):
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Stop('Another program holds the Step 14 or I2C bus lock.')
        bus = SMBus(1)
        try:
            yield bus
        finally:
            bus.close()


def byte(bus, addr, register):
    data = bus.read_byte_data(addr, register)
    need(type(data) is int and 0 <= data <= 255,
         'Invalid byte at 0x{:02x} register 0x{:02x}.'.format(addr, register))
    return data


def verify_off(bus, verbose=False):
    # One-byte register reads. Reject errno-as-data, bus pullups reading FF,
    # reserved bits, unknown board modes and channels missing FULL_OFF.
    failures = []
    for addr in PCAS:
        try:
            m1, m2, scale = (byte(bus, addr, r) for r in (0, 1, 0xfe))
            off = [byte(bus, addr, 9 + 4 * i) for i in range(16)]
            count = sum(1 for x in off if x & 16)
            if verbose:
                say('0x{:02X} MODE1=0x{:02X} MODE2=0x{:02X} PRE_SCALE={} FULL_OFF={}/16'.format(
                    addr, m1, m2, scale, count))
            # Accept the observed sleeping reset and idle Step 14 states.
            need((m1 & 0x7f, m2, scale) in ((0x11, 4, 30), (0x20, 4, 121), (1, 4, 121)),
                 'unexpected PCA configuration')
            need(all(x < 32 for x in off), 'invalid LEDn_OFF_H register')
            need(count == 16, 'one or more PWM channels are not FULL_OFF')
        except (OSError, ValueError, Stop) as exc:
            failures.append('0x{:02X} {}'.format(addr, exc))
    need(not failures, ' | '.join(failures))
    if verbose:
        say('32/32 PWM channels FULL_OFF. This says nothing about relay voltage.')


def driver():
    import Jetson.GPIO as gpio
    model = str(getattr(gpio, 'model', '')).upper()
    name = str(getattr(gpio, 'JETSON_INFO', {}).get('TYPE', '')).upper()
    need(model == 'JETSON_NANO' or name == 'JETSON NANO',
         'Expected original Jetson Nano, detected ' + str(model or name or 'unknown'))
    say('Jetson.GPIO {} | physical BOARD 11 and 24'.format(getattr(gpio, 'VERSION', '?')))
    return gpio


@contextmanager
def configured(gpio):
    gpio.setmode(gpio.BOARD)
    owned = []
    try:
        with warnings.catch_warnings():
            warnings.simplefilter('error')
            for p in PINS:
                # In-use warnings abort. Do not take over a pre-existing output.
                gpio.setup(p, gpio.OUT, initial=gpio.LOW)
                owned.append(p)
        yield
    finally:
        # Always try both inactive levels before releasing either pin.
        failed = []
        for p in owned:
            try:
                gpio.output(p, gpio.LOW)
            except BaseException:
                failed.append('OFF {}'.format(p))
        for p in owned:
            try:
                gpio.cleanup(p)
            except BaseException:
                failed.append('release {}'.format(p))
        need(not failed, 'Cut power immediately. GPIO errors on ' + ', '.join(failed))


def timed_request(gpio, pin, seconds, fd):
    need(pin in PINS and type(seconds) is int and 1 <= seconds <= 10,
         'Invalid target or duration.')
    # No I2C, terminal printing, blocking input or other GPIO requests while ON.
    # A hung I2C transaction therefore cannot extend an active test.
    need(not select.select([fd], [], [], 0)[0], 'Pending terminal input or session closed.')
    end = time.monotonic() + seconds
    try:
        gpio.output(pin, gpio.HIGH)
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return
            if select.select([fd], [], [], min(left, .05))[0]:
                raise Stop('Keyboard stop or terminal closed.')
    finally:
        gpio.output(pin, gpio.LOW)


def confirm(text):
    need(input('Type ' + text + ' > ').strip() == text, 'Cancelled.')


def live(bus, gpio, args):
    pin = args.live
    need(pin in PINS, 'Unsupported target.')
    need(sys.stdin.isatty() and sys.stdout.isatty(), 'Use an interactive SSH terminal.')
    fd = sys.stdin.fileno()
    need(termios.tcgetattr(fd)[3] & termios.ICANON, 'Use normal terminal line mode.')
    say('Physical BOARD 11 and 24. Both must be HIGH-trigger. LOW means OFF.')
    say('Selected BOARD {} for {} s. Other relay commanded OFF.'.format(pin, args.seconds))
    say('STOP unless both drivers are 3.3 V safe and biased OFF at boot/release.')
    say('Confirm the two V+ outputs are not wired together and check contact ratings.')
    say('If an unpowered continuity check still shows a short between them, cancel.')
    say('Support every leg. Keep clear. Have a physical cutoff ready. Stop all motion scripts.')
    if args.other:
        other = '0x41 hips/ankles' if pin == 24 else '0x40 knees'
        say('CROSS-CHECK | Meter clips must already be secure on the OTHER board, ' + other + '.')
        say('Measure DC volts between servo V+ and GND. Expected 0 V throughout.')
        say('If it rises to the supply voltage, cut power. Do not run any motion program.')
    else:
        say('Meter clips must already be secure. Black at buck OUT-, red at the selected NO.')
    say('If any check is uncertain, press Enter to cancel without configuring pins.')
    confirm('H JUMPERS OK {}'.format(pin))
    verify_off(bus)
    with configured(gpio):
        say('Both OFF requested. If already powered, stop and cut power.')
        say('Watch the opposite V+ during the timed request.' if args.other else
            'Read NO during the timed request.', 'Enter or Ctrl+C stops it early.')
        confirm('GO')
        say('Performing final FULL_OFF check, then requesting BOARD {} ON for {} s.'.format(
            pin, args.seconds))
        verify_off(bus)
        timed_request(gpio, pin, args.seconds, fd)
    say('Both OFF requested and pins released. Check both rails are off. Cut power if still active.')
    say('No voltage or contact feedback. Cut power before moving meter leads.')


def options(argv):
    p = argparse.ArgumentParser(description='Relay pair | physical BOARD 11 and 24 only',
                                allow_abbrev=False)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Read-only preflight, no pin setup')
    mode.add_argument('--live', type=int, choices=PINS, help='Request one relay ON once')
    p.add_argument('--seconds', type=int, choices=range(1, 11), metavar='1..10',
                   default=5, help='ON time, default 5 s')
    p.add_argument('--other', action='store_true', help='Show instructions for measuring the opposite board with --live.')
    args = p.parse_args(argv)
    if args.other and not args.live:
        p.error('--other needs --live 24 or --live 11.')
    return args


def main(argv=None):
    args = options(argv)
    if not args.live and not args.check:
        say(__doc__)
        return 0
    try:
        with stop_handlers(), hardware() as bus:
            verify_off(bus, verbose=True)
            gpio = driver()
            if args.check:
                say('Read-only check complete. No pins set. No trigger or contact verified.')
            else:
                live(bus, gpio, args)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        print('Stopped. ' + (str(exc) or type(exc).__name__), file=sys.stderr)
        if args.live:
            print('Check the physical cutoff. Treat the outputs as live until verified.',
                  file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
