"""Active-HIGH relay control for the assembled Spider Robot. Python 3.6+.

Call inside the device and session locks, after stopping other writers.
A fresh L1 enable owns one power cycle. Both outputs start LOW. No rearming
after shutdown, a watchdog trip or a failed start. HIGH requests and PCA
readbacks do not measure voltage. Always provide a physical power cutoff.
"""
from contextlib import contextmanager
import threading
import time

import relay_pair14 as pair

PINS = (11, 24)                 # Jetson.GPIO BOARD numbering, active HIGH
BOARDS = (0x40, 0x41)
SETTLE = .100                   # seconds after each HIGH, PWM remains FULL_OFF
WATCHDOG = .250                 # secondary guard against stalled user-space I/O
RELAY = {0x40: 24, 0x41: 11}    # confirmed physical header pins on this assembly


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def describe():
    return 'Active HIGH | BOARD {} -> 0x40 knees | BOARD {} -> 0x41 hips and ankles'.format(
        RELAY[0x40], RELAY[0x41])


class Supply:
    """One-shot supply with a software watchdog independent of the I2C loop."""
    def __init__(self, gpio, boards):
        self.gpio = gpio
        self.boards = tuple(sorted(set(boards)))
        require(self.boards and set(self.boards) <= set(BOARDS), 'Unknown or missing PCA board.')
        require(RELAY == {0x40: 24, 0x41: 11}, 'The relay pinout has changed.')
        self.pins = tuple(RELAY[a] for a in self.boards)
        self.index = 0
        self.next_at = None
        self.deadline = None
        self.lock = threading.RLock()
        self.closing = threading.Event()
        self.worker = threading.Thread(target=self._watch, name='relay-watch', daemon=True)
        self.failed = None
        self.ended = False
        self.ready = False

    def _cut(self):
        self.ended = True
        self.ready = False
        self.deadline = None
        errors = []
        for pin in PINS:
            try:
                self.gpio.output(pin, self.gpio.LOW)
            except BaseException:
                errors.append(str(pin))
        if errors:
            self.failed = 'CUT POWER NOW. Failed to drive LOW on BOARD ' + ', '.join(errors)

    def _check(self):
        if self.deadline is not None and time.monotonic() >= self.deadline:
            self.failed = 'Relay watchdog expired. Stop and check the controller and bus.'
            self._cut()
        if self.failed:
            raise ValueError(self.failed)
        require(not self.ended, 'Power session ended. No automatic restart.')

    def _watch(self):
        while not self.closing.wait(.020):
            with self.lock:
                if self.ended:
                    return
                try:
                    self._check()
                except ValueError:
                    return

    def off(self):
        with self.lock:
            if not self.ended or self.failed:
                self._cut()
            if self.failed:
                raise ValueError(self.failed)

    def beat(self):
        """Call only after a successful deadman poll. Never automatically re-enable."""
        with self.lock:
            self._check()
            if self.deadline is not None:
                self.deadline = time.monotonic() + WATCHDOG

    def advance(self, clock):
        """Nonblocking, once per fresh, held, neutral input sample until ready."""
        with self.lock:
            self._check()
            self.deadline = time.monotonic() + WATCHDOG
            if self.next_at is not None and clock.monotonic() < self.next_at:
                return False
            if self.index < len(self.pins):
                pin = self.pins[self.index]
                try:
                    self.gpio.output(pin, self.gpio.HIGH)
                    self.index += 1
                    self._check()
                    self.next_at = clock.monotonic() + SETTLE
                except BaseException:
                    self._cut()
                    raise
                return False
            self.ready = True
            return True

    def enable(self, poll, clock):
        """Keep polling for stop/release while contacts settle. No PWM or prompts."""
        previous = None
        try:
            while True:
                start = clock.monotonic()
                require(previous is None or start - previous < .040, 'Controller gap during relay start.')
                previous = start
                poll()
                require(clock.monotonic() - start < .020, 'Slow input during relay start.')
                if self.advance(clock):
                    return
                clock.sleep(.010)
        except BaseException:
            self.off()
            raise

    def check(self, address):
        with self.lock:
            self._check()
            require(self.ready and address in self.boards, 'Servo rail not enabled for this board.')


@contextmanager
def session(boards):
    require(pair.PINS == PINS and pair.PCAS == BOARDS, 'Relay helper version mismatch.')
    with pair.stop_handlers():
        gpio = pair.driver()
        try:
            with pair.configured(gpio):
                unit = Supply(gpio, boards)
                print(describe(), flush=True)
                print('If either relay powers both boards, stop. Check the two V+ feeds.', flush=True)
                print('Both commanded LOW. L1 will enable BOARD ' +
                      ', '.join(str(p) for p in unit.pins) + ' after READY.', flush=True)
                unit.worker.start()
                try:
                    yield unit
                finally:
                    try:
                        unit.off()
                    finally:
                        unit.closing.set()
                        unit.worker.join()
        except Warning as error:
            raise ValueError('GPIO setup warning. Check ownership and wiring. ' + str(error))


@contextmanager
def inhibited():
    """Prepare with both outputs driven LOW. No pin assignment needed."""
    with pair.stop_handlers():
        gpio = pair.driver()
        try:
            with pair.configured(gpio):
                yield
        except Warning as error:
            raise ValueError('GPIO setup warning. Check ownership and wiring. ' + str(error))


def connect(stack, args, channels):
    """Acquire the same GPIO and I2C locks for Step 12 and 13 write modes."""
    import fcntl
    import center14 as c
    require(args.write_pwm and args.supported and args.bus == 1, 'Use the supported robot on bus 1.')
    require(channels, 'No servo channels supplied.')
    joints = []
    for key, ch in channels.items():
        j = '.'.join(key)
        require(c.PINS.get(j) == (ch.address, ch.channel) and ch.prescale == c.P,
                'Wrong hardware mapping for ' + j + '. Check the assembled robot pinout and prescale.')
        joints.append(j)
    lock = stack.enter_context(open(str(c.HERE / '.center14.lock'), 'a'))
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    c.read_map()
    bus = stack.enter_context(c.hardware())
    supply = c.supply(stack, bus, joints)
    c.verify(bus)
    return bus, supply


def driver_cleanup(stack, driver, unit):
    """Register before opening. Cut power even if startup fails partway."""
    def shut():
        import center14 as c
        try:
            unit.off()
        finally:
            driver.close()
            c.verify(driver.bus, report=False)
    stack.callback(shut)


class FrameGate:
    """Wait for neutral and a fresh L1, then stagger power without blocking the IMU."""
    def __init__(self, unit):
        self.unit = unit
        self.rest = None
        self.starting = False

    def allow(self, request, clock, dead=.15, level=True):
        from math import hypot
        require(not request.stop, 'Circle stop requested.')
        if self.unit.ready:
            require(request.hold, 'L1 released. Output stopped.')
            self.unit.beat()
            return True
        centered = (max(hypot(request.lx, request.ly), abs(request.rx), abs(request.ry))
                    <= min(.15, dead) and not request.pose)
        if self.starting:
            require(centered and request.hold, 'L1 or controls changed during relay startup.')
        elif not request.hold:
            if not centered:
                self.rest = None
            elif self.rest is None:
                self.rest = clock.monotonic()
            return False
        elif not centered or self.rest is None or clock.monotonic() - self.rest < .35:
            self.rest = None
            return False
        else:
            self.starting = True
        require(level, 'Start with the body level.')
        return self.unit.advance(clock)
