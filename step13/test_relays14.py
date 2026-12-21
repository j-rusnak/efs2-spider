"""Offline checks for the relay interlocks. No real GPIO, gamepad, I2C or pinout."""
from contextlib import contextmanager, ExitStack, redirect_stdout
import io
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import center14 as c
import servo_power14 as p


class GPIO:
    BOARD, OUT, LOW, HIGH = 10, 1, 0, 1

    def __init__(self):
        self.levels = {}
        self.history = []
        self.raise_on_high = None
        self.raise_on_low = None
        self.transition = threading.Event()

    def setmode(self, mode):
        assert mode == self.BOARD

    def setup(self, pin, mode, initial):
        assert pin in (11, 24) and pin not in self.levels and mode == self.OUT and initial == 0
        self.levels[pin] = initial

    def output(self, pin, value):
        assert pin in self.levels
        if value:
            assert len(self.levels) == 2 and not self.levels[pin]
        self.history.append((pin, value))
        self.levels[pin] = value
        if not any(self.levels.values()):
            self.transition.set()
        if (value and self.raise_on_high == pin) or (not value and self.raise_on_low == pin):
            raise OSError('synthetic GPIO fault')

    def cleanup(self, pin):
        assert not any(self.levels.values())
        del self.levels[pin]

    @property
    def high(self):
        return [pin for pin, level in self.history if level]


class Clock:
    def __init__(self):
        self.t = 0.

    def monotonic(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


@contextmanager
def robot(raw):
    """Use production relay logic with a synthetic bus, GPIO and map."""
    gpio = GPIO()
    bus = c.Bus(raw)
    bus.supply = None
    @contextmanager
    def hardware():
        try:
            yield bus
        finally:
            raw.close()
    original = raw.write_i2c_block_data
    def write(board, reg, data):
        assert gpio.levels[p.RELAY[board]] == 1
        assert bus.supply.ready
        return original(board, reg, data)
    with ExitStack() as stack:
        directory = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        for hook in [patch.object(c, 'HERE', directory), patch.object(c, 'MAP', directory / 'pinout14.json'),
                     patch.object(c, 'hardware', hardware), patch.object(p.pair, 'driver', return_value=gpio),
                     patch.object(raw, 'write_i2c_block_data', write)]:
            stack.enter_context(hook)
        c.write_map(c.blank(), new=True)
        try:
            yield gpio
        finally:
            assert not gpio.levels, 'GPIO was not released'


class Interlocks(unittest.TestCase):
    def setUp(self):
        self.gpio = GPIO()
        self.clock = Clock()
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(p.pair, 'driver', return_value=self.gpio))
        self.stack.enter_context(redirect_stdout(io.StringIO()))

    def test_calibration_board_for_every_joint(self):
        for j, (board, _) in c.PINS.items():
            with p.session([board]) as supply:
                self.assertEqual(self.gpio.levels, {11:0, 24:0})
                self.assertRaises(ValueError, supply.check, board)
                supply.enable(lambda: None, self.clock)
                supply.check(board)
                self.assertRaises(ValueError, supply.check, 65 if board == 64 else 64)
                self.assertEqual(self.gpio.levels, {24:int(j.endswith('.k')), 11:int(not j.endswith('.k'))})
                for _ in range(10):
                    supply.beat()
                    supply.check(board)
                supply.off()
                self.assertRaises(ValueError, supply.advance, self.clock)
                self.assertEqual(self.gpio.levels, {11:0, 24:0})
            self.assertFalse(self.gpio.levels)
        self.assertEqual(self.gpio.high.count(24), 6)
        self.assertEqual(self.gpio.high.count(11), 12)

    def test_dual_start(self):
        with p.session([65,64,65]) as unit:
            self.assertFalse(unit.advance(self.clock))
            self.assertEqual(self.gpio.high,[24])
            self.assertRaises(ValueError,unit.check,64)
            self.clock.sleep(.101)
            self.assertFalse(unit.advance(self.clock))
            self.assertEqual(self.gpio.high,[24,11])
            self.clock.sleep(.101)
            self.assertTrue(unit.advance(self.clock))
            unit.check(64)
            unit.check(65)
        self.assertEqual(self.gpio.history[-2:],[(11,0),(24,0)])

    def test_release_during_delay(self):
        def read():
            if self.clock.t > .040:
                raise ValueError('L1 released')
        with p.session([64,65]) as unit:
            self.assertRaisesRegex(ValueError,'L1 released',unit.enable,read,self.clock)
            self.assertEqual(self.gpio.high,[24])
            self.assertFalse(any(self.gpio.levels.values()))
            self.assertRaises(ValueError,unit.check,64)

    def test_partial_start(self):
        self.gpio.raise_on_high = 11
        with self.assertRaises(OSError), p.session([64,65]) as unit:
            unit.enable(lambda: None,self.clock)
        self.assertFalse(self.gpio.levels)
        self.assertEqual(self.gpio.high,[24,11])

    def test_gpio_off_failure_tries_both(self):
        with self.assertRaisesRegex(ValueError, 'power immediately'), p.session([64,65]) as unit:
            unit.enable(lambda: None,self.clock)
            self.gpio.raise_on_low = 11
        self.assertEqual(self.gpio.history[-2:],[(11,0),(24,0)])

    def test_watchdog_latches(self):
        with self.assertRaisesRegex(ValueError,'watchdog'), p.session([64,65]) as unit:
            unit.enable(lambda: None,self.clock)
            self.assertTrue(self.gpio.transition.wait(2))
            self.assertFalse(any(self.gpio.levels.values()))
            self.assertRaises(ValueError,unit.beat)
            self.assertRaises(ValueError,unit.check,64)
            self.assertRaises(ValueError,unit.advance,self.clock)

    def test_invalid(self):
        for boards in ([],[0x42],[64,63]):
            with self.assertRaises(ValueError), p.session(boards):
                self.fail('invalid routing accepted')
        self.assertEqual(self.gpio.high,[])

    def test_offline(self):
        import zero14, sequence14
        with patch.object(p.pair,'driver',side_effect=AssertionError), \
             patch.object(c,'hardware',side_effect=AssertionError), \
             patch.object(c,'MAP', Path('/dev/null/no-file')):
            for app,args in [(zero14,[]),(sequence14,[]),(c,[]),(c,['relays'])]:
                self.assertEqual(app.main(args),0)

    def test_prepare(self):
        from test_loop12 import FakeBus
        import sys
        raw=FakeBus()
        with robot(raw) as gpio, patch('builtins.input',return_value='off'), \
                patch.object(sys.stdin,'isatty',return_value=True),patch.object(sys.stdout,'isatty',return_value=True):
            self.assertEqual(c.main(['prepare','--relays-off']),0)
            self.assertFalse(gpio.high)
            self.assertFalse(raw.frames)
            self.assertGreater(len(raw.writes),0)

    def test_legacy_wrong_pinout(self):
        from bench13 import raw_channels
        from types import SimpleNamespace
        old,_ = raw_channels('a','RM',64,[1,2],121,[310,313],[310,314])
        with self.assertRaisesRegex(ValueError,'Wrong hardware mapping'), ExitStack() as stack:
            p.connect(stack,SimpleNamespace(write_pwm=True, supported=True, bus=1),old)
        self.assertFalse(self.gpio.history)

    def test_ungated_bus_refused(self):
        from test_loop12 import FakeBus
        raw=FakeBus()
        bus=c.Bus(raw)
        with self.assertRaisesRegex(ValueError,'No relay session'):
            bus.send(64,22,[0,0,51,1])
        self.assertFalse(raw.frames)

    def test_control_gate(self):
        from loop12 import RELEASED,CENTER
        with p.session([65]) as unit:
            gate=p.FrameGate(unit)
            self.assertFalse(gate.allow(CENTER,self.clock))
            self.assertFalse(self.gpio.high)
            self.assertFalse(gate.allow(RELEASED,self.clock))
            self.clock.sleep(.5)
            self.assertFalse(gate.allow(CENTER,self.clock))
            self.assertEqual(self.gpio.high,[11])
            self.assertRaises(ValueError, gate.allow, RELEASED, self.clock)

    def test_cross_check_parser(self):
        for pin in (11,24):
            args = p.pair.options(['--live',str(pin),'--other'])
            self.assertTrue(args.other)
            self.assertEqual(args.live,pin)


if __name__ == '__main__':
    unittest.main(verbosity=2)
