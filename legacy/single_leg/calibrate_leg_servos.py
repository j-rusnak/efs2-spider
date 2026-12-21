#!/usr/bin/env python3
"""Control the first leg on a dedicated PCA9685, Jetson Nano I2C bus 1, address 0x40.

Run: python3 calibrate_leg_servos.py leg
At the prompt enter a joint and its tested pulse width, e.g. ankle 1500.
The previous single-servo bench modes take just a number, e.g. run with hip.

In your own Python program:
    from calibrate_leg_servos import open_controller, set_joint_us
    with open_controller() as bus:
        set_joint_us(bus, "ankle", 1500)  # Use a verified starting pulse.
        input("Press Enter to end the test. ")

Install python3-smbus with apt. Use a separate regulated 6 V supply on V+
and a common ground. Support the leg. Start with servo power off. The entire
board starts and finishes with PWM off. Keep the supply cutoff within reach.
"""

import argparse
from contextlib import closing, contextmanager
import fcntl
import signal
import sys
import time


I2C_BUS = 1
ADDRESS = 0x40
CHANNELS = {"hip": 0, "knee": 1, "ankle": 2}
MIN_US, MAX_US = 1400, 1600  # Narrow bench range around nominal center.
# First-motion window only. Use measurements from the mounted joints before widening.
LEG_LIMITS_US = {"knee": (1480, 1520), "ankle": (1480, 1520)}

MODE1, MODE2 = 0x00, 0x01
LED0_ON_L = 0x06
ALL_LED_OFF_H, PRE_SCALE = 0xFD, 0xFE
FULL_OFF = 0x10                 # LEDn_OFF_H bit 4
SLEEP, AUTO_INCREMENT, RESTART = 0x10, 0x20, 0x80  # MODE1 bits
PUSH_PULL = 0x04                # MODE2, non-inverted output, update on STOP
OSCILLATOR_HZ = 25_000_000      # Nominal internal oscillator
PWM_HZ = 50
PRESCALE = round(OSCILLATOR_HZ / (4096 * PWM_HZ)) - 1


def configure_board(bus):
    bus.write_byte_data(ADDRESS, ALL_LED_OFF_H, FULL_OFF)
    mode = bus.read_byte_data(ADDRESS, MODE1)
    running_mode = (mode | AUTO_INCREMENT) & ~(SLEEP | RESTART)
    # The prescale register is writable only while the oscillator is asleep.
    bus.write_byte_data(ADDRESS, MODE1, running_mode | SLEEP)
    bus.write_byte_data(ADDRESS, PRE_SCALE, PRESCALE)
    bus.write_byte_data(ADDRESS, MODE2, PUSH_PULL)
    bus.write_byte_data(ADDRESS, MODE1, running_mode)
    time.sleep(0.005)
    bus.write_byte_data(ADDRESS, MODE1, running_mode | RESTART)


@contextmanager
def open_controller():
    """Configure the dedicated board once and turn all its PWM outputs off on exit."""
    from smbus import SMBus

    # Both CLI modes and the Python API share this lock. A second copy must not
    # reset the first copy's active channels. The lock is released on close.
    with open(f"/dev/i2c-{I2C_BUS}", "rb", buffering=0) as device:
        try:
            fcntl.flock(device, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another control session is active. Exit it first.") from None
        with closing(SMBus(I2C_BUS)) as bus:
            try:
                configure_board(bus)
                yield bus
            finally:
                bus.write_byte_data(ADDRESS, ALL_LED_OFF_H, FULL_OFF)


def set_joint_us(bus, joint, pulse_us, *, limits=LEG_LIMITS_US):
    """Send a pulse width in microseconds to one joint. Other channels keep their setting."""
    if joint not in limits:
        raise ValueError("Choose a joint from " + ", ".join(limits) + ".")
    low, high = limits[joint]
    if type(pulse_us) is not int or not low <= pulse_us <= high:
        raise ValueError(f"{joint} accepts whole microseconds from {low} through {high}.")
    ticks = round(pulse_us * OSCILLATOR_HZ / ((PRESCALE + 1) * 1_000_000))
    register = LED0_ON_L + 4 * CHANNELS[joint]
    bus.write_i2c_block_data(ADDRESS, register, [0, 0, ticks & 0xFF, ticks >> 8])
    return ticks


def jog_servo(bus, joint):
    if joint == "leg":
        limits = LEG_LIMITS_US
        for name, (low, high) in limits.items():
            print(f"{name}: channel {CHANNELS[name]}, {low} to {high} us")
        prompt = "Joint and pulse (e.g. ankle 1500), or q > "
    else:
        limits = {joint: (MIN_US, MAX_US)}
        print(f"{joint.capitalize()} on channel {CHANNELS[joint]}, {MIN_US} to {MAX_US} us.")
        prompt = "Pulse (us) or q > "
    print("All outputs start off. Support the leg before turning on servo power.")
    while True:
        entry = input(prompt).strip().lower()
        if entry == "q":
            return
        fields = entry.split() if joint == "leg" else [joint, entry]
        if len(fields) != 2:
            print("Enter a joint and pulse width, e.g. ankle 1500.")
            continue
        name, value = fields
        try:
            pulse_us = int(value)
        except ValueError:
            print("Enter a whole number of microseconds.")
            continue
        try:
            ticks = set_joint_us(bus, name, pulse_us, limits=limits)
        except ValueError as error:
            print(error)
            continue
        print(f"{name}: channel {CHANNELS[name]} requested {pulse_us} us ({ticks} ticks).")


def stop_on_signal(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description="Control the assembled knee and ankle, or jog one loose servo.")
    parser.add_argument("joint", choices=("leg",) + tuple(CHANNELS),
                        help="Choose leg for the mounted joints or a joint name for a loose-servo bench test.")
    args = parser.parse_args()
    signal.signal(signal.SIGHUP, stop_on_signal)
    signal.signal(signal.SIGTERM, stop_on_signal)
    with open_controller() as bus:
        jog_servo(bus, args.joint)
    print("PWM outputs off. Switch off servo power before changing plugs.")


if __name__ == "__main__":
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print()
    except ModuleNotFoundError as error:
        if error.name != "smbus":
            raise
        sys.exit("Install python3-smbus with apt and run this with /usr/bin/python3.")
    except RuntimeError as error:
        sys.exit(str(error))
    except OSError as error:
        sys.exit(f"I2C error: {error}. Switch off servo power and check device access, bus 1, address 0x40, and wiring.")
