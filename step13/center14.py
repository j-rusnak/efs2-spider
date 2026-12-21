#!/usr/bin/env python3
"""Step 14. One positional servo at a time on the Spider Robot, Jetson bus 1.

Run next to the Step 13 scripts and measured DualSense maps. Python 3.6+.
  python3 center14.py                          offline pinout, no devices
  python3 center14.py check                    read only, all 32 outputs
  python3 center14.py relays                    show relay assignments
  python3 center14.py prepare --relays-off       both pins LOW, confirm 0 V
  python3 center14.py practice RM.k            USB or Bluetooth, no I2C
  python3 center14.py free --help              unloaded, horn disengaged
  python3 center14.py trim --help              mounted, verified start only

Preparation requires both servo rails off. Live output uses BOARD 11 and 24.
The relays must be separate, active HIGH and inactive when GPIO is released.
It can also recover the observed 0x40 MODE1=0x01, MODE2=0x04, PRE_SCALE=121
configuration if both boards have every output FULL_OFF. Live checks stay strict.
Use a level, supported rig and a separate cutoff. No software can detect V+,
OE, an incorrectly connected servo, a hard stop, or the actual shaft angle.
If a process or I2C stalls the board can keep pulsing. Cut servo power first.
The live bench modes use the wired USB deadman from Step 13. Never walk here.
"""
import argparse
import fcntl
import json
import os
import signal
import sys
import tempfile
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path
import servo_power14 as power

HERE = Path(__file__).resolve().parent
MAP = HERE / 'pinout14.json'
BOARDS = (0x40, 0x41)
P = round(25000000 / (4096 * 50)) - 1  # 121. Nominal, not measured.
NEUTRAL = round(.0015 * 25000000 / (P + 1))  # free-shaft nominal reference only
PINS = {}
for n, leg in enumerate('LF RF LM RM LR RR'.split(), 1):
    PINS[leg+'.h'] = (0x41, n+6)
    PINS[leg+'.k'] = (0x40, n)
    PINS[leg+'.a'] = (0x41, n)
ORDER = sorted(PINS, key=PINS.get)


def need(ok, message):
    if not ok:
        raise ValueError(message)


def say(*parts):
    print(*parts, flush=True)


def unique(items):
    obj = dict(items)
    need(len(obj) == len(items), 'Duplicate key in pinout14.json.')
    return obj


def blank():
    return dict(bus=1, joints={j: dict(address=a, channel=c, zero_ticks=None,
                                        prescale=None) for j, (a, c) in PINS.items()})


def validate(data):
    need(isinstance(data, dict) and type(data.get('bus')) is int and data['bus'] == 1,
         'Expected bus 1 in pinout14.json.')
    rows = data.get('joints')
    need(isinstance(rows, dict) and set(rows) == set(PINS) and
         len(set(PINS.values())) == 18, 'Expected the 18 confirmed joints exactly once.')
    for j, (a, ch) in PINS.items():
        r = rows[j]
        need(isinstance(r, dict) and type(r.get('address')) is int and
             type(r.get('channel')) is int and (r['address'], r['channel']) == (a, ch),
             'Wiring mismatch for '+j+'. Stopped before output.')
        need('prescale' in r and 'zero_ticks' in r, 'Missing calibration fields for '+j)
        p, z = r['prescale'], r['zero_ticks']
        need((p is None or (type(p) is int and p == P)) and
             (z is None or (type(z) is int and 0 < z < 4096 and p == P)),
             'Check saved divider and zero for '+j+'. Existing file preserved.')
    return data


def read_map():
    return validate(json.loads(MAP.read_text(encoding='utf8'), object_pairs_hook=unique))


def write_map(data, new=False):
    # Keep the previous file until the new content has been written and flushed.
    payload = json.dumps(validate(data), indent=4, allow_nan=False) + '\n'
    fd, tmp = tempfile.mkstemp(dir=str(MAP.parent), prefix='.zero14-')
    try:
        with os.fdopen(fd, 'w') as f:
            f.write(payload)
            f.flush()
            os.fsync(f.fileno())
        if new:
            os.link(tmp, str(MAP))  # exclusive create
        else:
            os.replace(tmp, str(MAP))
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def label(j):
    a, ch = PINS[j]
    return '{}  0x{:02x} ch{}'.format(j, a, ch)


def show_map(data):
    for j in ORDER:
        z = data['joints'][j]['zero_ticks']
        print('{:18} zero {}'.format(label(j), '--' if z is None else str(z)+' ticks'))


class Bus:
    """Reject invalid SMBus return values, including negative errno as data."""
    def __init__(self, device):
        self.dev = device
        self.supply = None

    def read_byte_data(self, a, r):
        v = self.dev.read_byte_data(a, r)
        if type(v) is not int or not 0 <= v <= 255:
            raise OSError('Bad I2C read on {:#04x} register {:#04x}: {}'.format(a, r, v))
        return v

    def write_byte_data(self, a, r, v):
        result = self.dev.write_byte_data(a, r, v)
        if result not in (None, 0):
            raise OSError('PCA9685 byte write failed: '+str(result))

    def read_i2c_block_data(self, a, r, n):
        data = self.dev.read_i2c_block_data(a, r, n)
        need(len(data) == n and all(type(x) is int and 0 <= x < 256 for x in data),
             'Invalid I2C block read.')
        return data

    def send(self, a, reg, data):
        need(self.supply is not None, 'No relay session for this PWM write.')
        self.supply.check(a)
        result = self.dev.write_i2c_block_data(a, reg, data)
        if result not in (None, 0):
            raise OSError('PCA9685 block write failed: '+str(result))

    write_i2c_block_data = send


def supply(stack, bus, joints):
    addresses = {PINS[j][0] for j in joints}
    unit = stack.enter_context(power.session(addresses))
    bus.supply = unit
    return unit


@contextmanager
def hardware():
    from jetson12 import bus_open
    with open('/dev/i2c-1', 'rb', buffering=0) as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        raw = bus_open(1)
        try:
            yield Bus(raw)
        finally:
            raw.close()


def modes(bus, a):
    return tuple(bus.read_byte_data(a, r) for r in (0, 1, 0xfe))


def verify(bus, ready=True, report=True):
    # Check both chips, including all unassigned pins. Never use the all-call address.
    good = True
    all_off = True
    recover_40 = False
    for a in BOARDS:
        m, m2, divider = modes(bus, a)
        values = [bus.read_byte_data(a, 9+4*i) for i in range(16)]
        need(all(x < 32 for x in values), 'Invalid PCA output register. Check bus and power.')
        disabled = sum(bool(x & 16) for x in values)
        all_off &= disabled == 16
        active = (m & 0x7f, m2, divider) == (0x20, 4, P)
        if report:
            say('0x{:02x} MODE1=0x{:02x} MODE2=0x{:02x} PRE_SCALE={} FULL_OFF={}/16'.format(
                a, m, m2, divider, disabled))
            if m & 0x10:
                say('  Asleep. The internal oscillator is off.')
            elif not m & 0x20:
                say('  Auto-increment is off. Step 14 needs it for block writes.')
        if ready:
            good &= active and disabled == 16
        else:
            # Only prepare_both() passes ready=False. A legacy idle configuration on
            # the knee board is recoverable only with 32/32 channels off.
            reset = (m, m2, divider) == (0x11, 4, 30)
            legacy = a == 0x40 and (m, m2, divider) == (0x01, 4, P)
            recover_40 |= legacy
            good &= reset or ((active or legacy) and disabled == 16)
    if ready:
        need(good, 'Boards not ready. Isolate servo power and check setup.')
    else:
        if recover_40:
            need(all_off, 'Recovery requires 32/32 FULL_OFF. Leave servo power disconnected.')
        need(good, 'Unexpected board state. Keep servo power off. Stop other writers and inspect both boards.')
        if recover_40 and report:
            say('Recovering idle board 0x40. All 32 outputs are FULL_OFF.')


def prepare_both(bus):
    from servo12 import prepare
    verify(bus, ready=False)
    say('Configuring nominal 50 Hz on both dedicated boards with V+ off.')
    try:
        for a in BOARDS:
            prepare(bus, a, P)
        verify(bus)
    except BaseException:
        for a in BOARDS:
            try:
                bus.write_byte_data(a, 0xfd, 16)
            except Exception:
                pass
        raise


def stop_signal(*_):
    raise KeyboardInterrupt


def get_pad(stack, device, live):
    import pad13
    from jetson12 import USBPad
    path, dev, ec = pad13.discover(stack, device)
    transport = dev.info.bustype
    need(transport == 3 or (not live and transport == 5),
         'Use the verified wired USB DualSense for live bench output.')
    if transport == 5:
        from wireless13 import load
        profile = load(path, dev, ec)
    else:
        profile = pad13.load(dev, ec)
    need(profile['axes'] == [0, 1, 2, 5] and
         all(profile['buttons'][k] == v for k, v in
             [('Circle', 306), ('X', 305), ('L1', 308), ('R1', 309)]) and
         profile['signs'] == [1, 1, 1, 1], 'Controller mapping differs from the confirmed layout.')
    pad = USBPad(dev, ec, 'ABS_RX', 'ABS_RY', profile=profile)
    pad.latch_pose = True
    need(getattr(pad, 'uses_live_axes', False), 'Install the Step 13 v2 stick reader.')
    say('USB' if transport == 3 else 'Bluetooth', path, dev.name)
    return pad


class Output:
    """Only one 4-byte LEDn register group can ever be enabled."""
    def __init__(self, bus, joint, first, low, high):
        self.bus = bus
        self.a, self.ch = PINS[joint]
        self.first, self.low, self.high = first, low, high
        self.previous = None
        self.attempted = False
        self.other = [(b, i) for b in BOARDS for i in range(16)
                      if (b, i) != (self.a, self.ch)]
        self.index = 0

    def audit(self):
        """Check one unused output per poll while L1 is held."""
        if self.bus is None:
            return
        b, ch = self.other[self.index]
        self.index = (self.index + 1) % len(self.other)
        need(self.bus.read_byte_data(b, 9+4*ch) & 16,
             'Unexpected active output {:#04x} ch{}. Cut servo power.'.format(b, ch))

    def set(self, ticks):
        need(type(ticks) is int and self.low <= ticks <= self.high and
             (ticks == self.first if self.previous is None else abs(ticks-self.previous) == 1),
             'Refusing an unverified step.')
        if self.bus is not None:
            a, r = self.a, 6 + 4*self.ch
            m, m2, p = modes(self.bus, a)
            need((m & 0x7f, m2, p) == (0x20, 4, P), 'Board configuration changed.')
            data = [0, 0, ticks & 255, ticks >> 8]
            self.attempted = True
            self.bus.send(a, r, data)
            need([self.bus.read_byte_data(a, r+i) for i in range(4)] == data,
                 'Pulse readback mismatch.')
        self.previous = ticks

    def close(self):
        if self.attempted:
            try:
                # Prioritize the selected board. Still try the other if a write fails.
                failed = []
                for a in (self.a, BOARDS[1] if self.a == BOARDS[0] else BOARDS[0]):
                    try:
                        self.bus.write_byte_data(a, 0xfd, 16)
                    except Exception:
                        failed.append(a)
                verify(self.bus, report=False)
                need(not failed, 'FULL_OFF failed on '+str(failed))
            except BaseException as e:
                raise RuntimeError('CUT SERVO POWER NOW. FULL_OFF could not be verified.') from e


def run_pad(pad, out):
    unit = getattr(out.bus, 'supply', None)
    try:
        return _poll_pad(pad, out, unit)
    finally:
        # Drop the relay requests before potentially slow FULL_OFF I2C cleanup.
        if unit is not None:
            unit.off()


def _poll_pad(pad, out, unit):
    """A deliberate neutral -> L1 edge, one step per deflection. No auto-repeat."""
    t0 = time.monotonic()
    neutral_since = armed = previous = None
    ready = False
    centered = True
    last_step = -100.
    say('Center both sticks and release all buttons. Hold L1 only after READY.')
    say('Recenter between taps. Pause half a second after enabling and between steps.')
    while True:
        start = time.monotonic()
        if previous is not None and start-previous > .040:
            raise ValueError('Controller poll gap exceeded 40 ms.')
        previous = start
        s = pad.get()
        now = time.monotonic()
        need(now-start <= .020, 'Slow controller read.')
        need(not s.stop, 'Circle stop. No center saved.')
        need(not s.pose, 'R1 stop. No center saved.')
        if armed is None:
            need(now-t0 < 45, 'Timed out before enabling.')
            still = max(map(abs, s[:4])) < .15
            if getattr(pad, 'profile', None):
                expected = {pad.profile['buttons']['L1']} if s.hold else set()
                still = still and pad.raw_keys == expected
            if not still or (s.hold and not ready):
                ready, neutral_since = False, None
            elif not s.hold:
                if neutral_since is None:
                    neutral_since = now
                elif not ready and now-neutral_since >= .35:
                    say('READY. Hold L1 with sticks centered. Tap left stick right/left for +/-1 tick.')
                    ready = True
            elif ready:
                if unit is not None:
                    # A later change to either PCA during a prompt must abort.
                    verify(out.bus, report=False)

                    def check_hold():
                        state = pad.get()
                        need(state.hold and not state.stop and not state.pose and
                             max(map(abs, state[:4])) < .15 and
                             pad.raw_keys == {pad.profile['buttons']['L1']},
                             'Hold L1 alone and keep both sticks centered during relay start.')

                    unit.enable(check_hold, time)
                    unit.check(out.a)
                    # Enabling polls separately. Resume the original 40 ms loop now.
                    previous = start = now = time.monotonic()
                armed = last_step = now
                out.set(out.first)
                status = 'BOARD {} HIGH requested.'.format(unit.pins[0]) if unit else 'Practice.'
                say('Holding', out.first, 'ticks.', status, 'Release L1 to finish. Circle cancels.')
        elif not s.hold:
            return out.previous
        else:
            need(now-armed < 60., '60 s bench timeout. No center saved.')
            if unit is not None:
                unit.beat()
            out.audit()
            need(time.monotonic()-start <= .020, 'Slow I2C audit.')
            if abs(s.lx) < .18:
                centered = True
            elif centered and abs(s.lx) >= .65:
                centered = False
                if now-last_step >= .35:
                    new = out.previous + (1 if s.lx > 0 else -1)
                    if out.low <= new <= out.high:
                        out.set(new)
                        last_step = now
                        say('Ticks', new)
                    else:
                        say('Bound reached. No change.')
        elapsed = time.monotonic() - start
        need(elapsed < .040, 'Session delay exceeded 40 ms.')
        time.sleep(max(0., .015-elapsed))


def settings(args):
    if args.mode == 'trim':
        n, (lo, hi) = args.at, args.window
        need(280 <= lo <= n <= hi <= 335 and lo < hi and hi-lo <= 12,
             'Use a verified start and narrow window (at most 12 ticks total within 280..335).')
        return n, lo, hi
    if args.mode == 'free':
        return NEUTRAL, NEUTRAL-1, NEUTRAL+1
    return NEUTRAL, NEUTRAL-4, NEUTRAL+4


def trial(args, config):
    joint = args.joint
    live = args.mode != 'practice'
    first, lo, hi = settings(args)
    say(label(joint), '| start', first, '| bounds', lo, hi, '| PRE_SCALE', P)
    if live:
        need(args.write_pwm and args.supported, 'Live output requires --supported and --write-pwm.')
        need(sys.stdin.isatty() and sys.stdout.isatty(), 'Use an attended terminal.')
        say('LIVE BENCH. Stop other servo software. Keep physical cutoff in reach.')
        say('Servo V+ must still be OFF. Confirm correct voltage, current capacity and polarity.')
        if args.mode == 'free':
            say('Disconnect the mechanical load. The horn must be disengaged. No zero will be saved.')
        else:
            say('Support the chassis and all links. Confirm the indicated start and both bounds')
            say('are already known safe for this mounted joint at this board and prescale.')
        token = args.mode+' '+joint
        need(input('Confirm these checks by typing "'+token+'" > ').strip() == token, 'Cancelled.')
    else:
        say('PRACTICE. No I2C, no PWM, no saving. Values are examples.')
    with ExitStack() as stack:
        pad = get_pad(stack, args.device, live)
        bus = stack.enter_context(hardware()) if live else None
        if live:
            supply(stack, bus, [joint])
            verify(bus)
            say('ALL 32 FULL_OFF. L1 will request servo power. Keep the robot supported.')
            need(input('Press Enter when ready, q to cancel > ').strip() == '', 'Cancelled.')
            verify(bus, report=False)
        out = Output(bus, joint, first, lo, hi)
        stack.callback(out.close)
        final = run_pad(pad, out)
    if not live:
        say('Practice complete. Last simulated tick', final, '| no PWM or changes.')
        return
    say('L1 released. FULL_OFF verified. Both relays commanded LOW. Last ticks', final)
    if args.mode == 'free':
        say('Unloaded check only. Confirm the intended shaft moved and held position.')
        return
    say('Only record the drawing zero if you observed it at this count before release.')
    say('Previous zero:', config['joints'][joint]['zero_ticks'])
    phrase = 'save {} {}'.format(joint, final)
    if input('With V+ OFF type "'+phrase+'" to record, or Enter to discard > ').strip() == phrase:
        latest = read_map()
        need(latest == config, 'Pinout changed during the session. No save.')
        latest['joints'][joint].update(zero_ticks=final, prescale=P)
        write_map(latest)
        say('Recorded', label(joint), 'in', MAP.name)
    else:
        say('No change.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                     allow_abbrev=False)
    sub = parser.add_subparsers(dest='mode')
    sub.add_parser('check', help='Read both boards without writes.')
    sub.add_parser('relays', help='Show the relay pinout. No device access.', allow_abbrev=False)
    g = sub.add_parser('prepare', help='With servo power off, set both boards FULL_OFF.',
                       allow_abbrev=False)
    how = g.add_mutually_exclusive_group(required=True)
    how.add_argument('--power-disconnected', action='store_true', help='Servo supply physically isolated.')
    how.add_argument('--relays-off', action='store_true', help='Drive pins LOW and confirm both rails read 0 V.')
    for cmd, info in [('practice','Test the saved PS5 controls without any I2C or file writes.'),
                      ('free','Horn detached only. Nominal 1500 us start, +/-1 tick. No saving.'),
                      ('trim','Supported linkage. Verified starting tick and narrow limits required.')]:
        g = sub.add_parser(cmd, description=info, help=info, allow_abbrev=False)
        g.add_argument('joint', choices=ORDER)
        g.add_argument('--device', default='auto')
        if cmd != 'practice':
            g.add_argument('--write-pwm', action='store_true', required=True)
            g.add_argument('--supported', action='store_true', required=True,
                           help='Supported rig, safe setup and independent servo cutoff.')
        if cmd == 'trim':
            g.add_argument('--at', required=True, type=int, help='Verified starting ticks on this setup')
            g.add_argument('--window', nargs=2, type=int, required=True, metavar=('MIN', 'MAX'))
    args = parser.parse_args(argv)
    live = args.mode in ('free','trim')
    try:
        with ExitStack() as stack:
            for sig in (signal.SIGHUP, signal.SIGTERM):
                stack.callback(signal.signal, sig, signal.signal(sig, stop_signal))
            if args.mode in ('prepare', 'trim', 'free'):
                lock = stack.enter_context(open(str(HERE/'.center14.lock'), 'a'))
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            exists = os.path.lexists(str(MAP))
            need(not live or exists, 'First run center14.py prepare --relays-off with V+ verified off.')
            data = read_map() if exists else validate(blank())
            if args.mode == 'relays':
                say(power.describe())
                say('Routing only. No GPIO, I2C or servo writes.')
            elif args.mode == 'prepare':
                if args.relays_off:
                    need(sys.stdin.isatty() and sys.stdout.isatty(), 'Use an attended terminal.')
                    stack.enter_context(power.inhibited())
                    say('BOARD 11 and 24 commanded LOW. Measure both V+ to GND. Keep clear.')
                    need(input('If BOTH measure 0 V, type "off" > ').strip() == 'off',
                         'Cancelled before setup.')
                with hardware() as bus:
                    prepare_both(bus)
                if not exists:
                    write_map(data, new=True)
                say('READY | 32/32 FULL_OFF |', MAP.name, '|', label('RM.k'))
                say('Keep servo power off for practice.')
            elif args.mode == 'check':
                with hardware() as bus:
                    verify(bus)
                say('Read only. Both boards ready. All outputs FULL_OFF.')
            elif args.mode is None:
                show_map(data)
                say('Offline only.', 'Loaded '+MAP.name if exists else 'Built-in plan. No file created.')
            else:
                trial(args, data)
        return 0
    except (OSError, EOFError, ValueError, RuntimeError, ImportError, AttributeError, TypeError,
            KeyboardInterrupt) as exc:
        if live:
            print('CUT SERVO POWER. Keep assembly supported.', file=sys.stderr)
        print('Stopped.', str(exc) or 'Interrupted.', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
