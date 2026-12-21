#!/usr/bin/env python3
"""Bench control of two positional servos with a Sony DualSense (Python 3.6+).

Jetson, pad connected by USB data cable or Bluetooth
    python3 ps5_leg.py
    python3 ps5_leg.py --live

Alternatively, put this file in the Jetson user's home folder and run on a
Windows PC with the controller paired to the PC and OpenSSH installed.
From PowerShell in the download folder, replace USER@JETSON with your SSH login.
    scp ps5_leg.py USER@JETSON:ps5_leg.py
    py -m pip install hidapi
    py ps5_leg.py --ssh USER@JETSON
    py ps5_leg.py --ssh USER@JETSON --live

The default mode only shows inputs and simulated targets. Live mode needs
python3-smbus on the Jetson and exclusive use of the PCA9685. Stop other
servo programs first. This script resets ALL outputs on entry and exit.

Support the leg and start with the servo supply off. Verify the channel numbers,
home positions and limits on your actual linkage before using --live. Wait for
the live prompt, power the servos, center the sticks and then press L1. The
first press commands both homes. The program cannot read actual servo position.
Centering a stick or releasing L1 holds the last commanded position. Circle,
Ctrl+C or a lost input stream ends the session and requests PWM off. The leg
may go limp. A software stop cannot cut power or protect against every fault.
Keep the physical power cutoff accessible.
"""

import argparse
from contextlib import closing, contextmanager
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time
import zlib

# Edit these values only after measuring each joint separately.
# Each tuple is (channel, home_us, low_us, high_us, direction).
KNEE = (1, 1500, 1480, 1520, +1)
ANKLE = (2, 1500, 1480, 1520, +1)
BUS, ADDRESS = 1, 0x40
RATE = 30.0          # microseconds of target change per second at full stick
DEAD_ZONE = 0.12
PERIOD = 0.020       # about 50 updates per second
TIMEOUT = 0.30       # abandon this session if fresh controller reports stop
SONY, DUALSENSE = 0x054C, 0x0CE6


def stick(raw_y):
    """Convert the vertical stick reading to -1..+1, with up positive."""
    y = (127.5 - raw_y) / 127.5
    if abs(y) <= DEAD_ZONE:
        return 0.0
    return (y - (DEAD_ZONE if y > 0 else -DEAD_ZONE)) / (1 - DEAD_ZONE)


def jog(target, speed, dt, joint):
    """Adjust a position target a little at each step. Keep fractional changes."""
    channel, home, low, high, direction = joint
    target += direction * speed * RATE * dt
    return max(low, min(high, target))


def say(message):
    print(message, file=sys.stderr, flush=True)


def control(sample, bus):
    """This is the main loop. sample() returns the two Y axes, L1 and Circle."""
    knee, ankle = KNEE[1], ANKLE[1]
    enabled = False
    ready = False
    last_command = None
    last_display = 0.0
    mode = 'SIMULATION (no I2C)' if bus is None else 'LIVE (outputs start off)'
    say(mode + ' | Center both sticks with L1 released, then hold L1 to jog.')
    say('Left = knee, right = ankle. Circle exits. First enable commands both homes.')
    previous = time.monotonic()
    while True:
        left, right, l1, circle = sample()
        now = time.monotonic()
        elapsed = now - previous
        previous = now
        if elapsed > TIMEOUT:
            raise TimeoutError('Controller update timed out.')
        if circle:
            return
        y1, y2 = stick(left), stick(right)
        centered = y1 == 0 and y2 == 0
        if not l1:
            enabled = False
            ready = centered
        elif not enabled:
            enabled = ready and centered
            ready = False

        if enabled:
            # A delayed frame should never cause a large step.
            dt = min(elapsed, 2 * PERIOD)
            knee = jog(knee, y1, dt, KNEE)
            ankle = jog(ankle, y2, dt, ANKLE)
            command = round(knee), round(ankle)
            if command != last_command:
                if bus is not None:
                    move(bus, KNEE, command[0])
                    move(bus, ANKLE, command[1])
                last_command = command

        if now - last_display >= 0.15:
            state = 'JOG' if enabled else ('HOLD' if last_command else 'OFF')
            if l1 and not enabled:
                state = 'Release L1 and center both sticks'
            say(f'{state} | L1={int(l1)}  left={y1:+.2f}  right={y2:+.2f}  '
                f'knee={round(knee)} us  ankle={round(ankle)} us')
            last_display = now
        time.sleep(max(0.0, PERIOD - (time.monotonic() - now)))


# PCA9685 driver. The board supplies the repeating pulses between commands.
OSC = 25_000_000
PRESCALE = round(OSC / (4096 * 50)) - 1
MODE1, MODE2, ALL_OFF_H, PRE_SCALE = 0x00, 0x01, 0xFD, 0xFE


def move(bus, joint, pulse_us):
    channel, home, low, high, direction = joint
    if not low <= pulse_us <= high:
        raise ValueError('Pulse outside the joint limits.')
    ticks = round(pulse_us * OSC / ((PRESCALE + 1) * 1_000_000))
    reg = 0x06 + 4 * channel
    bus.write_i2c_block_data(ADDRESS, reg, [0, 0, ticks & 255, ticks >> 8])


@contextmanager
def controller(live):
    if not live:
        yield None
        return
    import fcntl
    from smbus import SMBus

    if KNEE[0] == ANKLE[0]:
        raise ValueError('Use distinct channels.')
    for channel, home, low, high, direction in (KNEE, ANKLE):
        if not (0 <= channel < 16 and 0 < low <= home <= high < 20000
                and direction in (-1, 1)):
            raise ValueError('Check the joint settings.')
    with open(f'/dev/i2c-{BUS}', 'rb', buffering=0) as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Close the other servo program first.') from None
        with closing(SMBus(BUS)) as bus:
            try:
                bus.write_byte_data(ADDRESS, ALL_OFF_H, 0x10)
                mode = (bus.read_byte_data(ADDRESS, MODE1) | 0x20) & ~0x90
                bus.write_byte_data(ADDRESS, MODE1, mode | 0x10)  # sleep
                bus.write_byte_data(ADDRESS, PRE_SCALE, PRESCALE)
                bus.write_byte_data(ADDRESS, MODE2, 0x04)
                bus.write_byte_data(ADDRESS, MODE1, mode)         # wake
                time.sleep(0.005)
                bus.write_byte_data(ADDRESS, MODE1, mode | 0x80)  # restart
                yield bus
            finally:
                bus.write_byte_data(ADDRESS, ALL_OFF_H, 0x10)
                say('PWM disabled on all channels. Switch off servo power.')


# A real DualSense sends periodic HID reports even when the sticks are still.
# This lets the timeout distinguish holding a stick from losing the connection.
def decode(data):
    """Return left Y, right Y, L1, Circle for USB or either Bluetooth mode."""
    if not data:
        raise OSError('Controller disconnected.')
    if data[0] == 1 and len(data) == 64:             # USB
        axes, buttons = 1, 8
    elif data[0] == 1 and len(data) in (10, 78):    # basic BT, padded on Windows
        axes, buttons = 1, 5
    elif data[0] == 0x31 and len(data) == 78:       # enhanced BT
        if zlib.crc32(b'\xa1' + data[:-4]) != int.from_bytes(data[-4:], 'little'):
            raise ValueError('Bad Bluetooth report checksum.')
        axes, buttons = 2, 9
    else:
        raise ValueError(f'Unexpected DualSense report {data[0]:#x}, {len(data)} bytes.')
    return (data[axes + 1], data[axes + 3],
            bool(data[buttons + 1] & 1), bool(data[buttons] & 0x40))


def find_pad():
    paths = []
    for entry in Path('/sys/class/hidraw').glob('hidraw*'):
        try:
            info = (entry / 'device' / 'uevent').read_text()
        except FileNotFoundError:
            continue
        for line in info.splitlines():
            if line.startswith('HID_ID='):
                vid, pid = line.split(':')[-2:]
                if (int(vid, 16), int(pid, 16)) == (SONY, DUALSENSE):
                    paths.append('/dev/' + entry.name)
    if len(paths) != 1:
        raise RuntimeError(f'Found {len(paths)} standard DualSense devices. Connect one '
                           'by USB data cable or Bluetooth, or use --ssh on your PC.')
    return paths[0]


def latest(read_now):
    """Drain queued reports. Keep a Circle press even if it was brief."""
    sample = None
    for _ in range(256):
        data = read_now()
        if data is None:
            return sample
        sample = decode(data)
        if sample[3]:
            return sample
    raise RuntimeError('Too many queued reports. Restart with the sticks centered.')


def read_pad(fd):
    def nonblocking_read():
        try:
            return os.read(fd, 128)
        except BlockingIOError:
            return None
    if not select.select([fd], [], [], TIMEOUT)[0]:
        raise TimeoutError('No new DualSense reports.')
    state = latest(nonblocking_read)
    if state is None:
        raise OSError('No controller data.')
    return state


# Optional PC route. The Jetson requests one fresh sample at a time through
# the existing SSH service. No additional network listener is needed.
def from_pc():
    sys.stdout.buffer.write(b'?')
    sys.stdout.buffer.flush()
    deadline = time.monotonic() + TIMEOUT
    packet = b''
    while len(packet) < 4:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([0], [], [], remaining)[0]:
            raise TimeoutError('No fresh input from PC.')
        part = os.read(0, 4 - len(packet))
        if not part:
            raise OSError('PC disconnected.')
        packet += part
    if packet[2] > 1 or packet[3] > 1:
        raise ValueError('Invalid button data.')
    return packet


def bridge(destination, live):
    import hid  # pip install hidapi on the PC only
    if not destination or destination.startswith('-') or any(c.isspace() for c in destination):
        raise ValueError('Use a single SSH destination, e.g. username@192.168.1.10.')
    command = 'python3 -u ~/ps5_leg.py --receiver' + (' --live' if live else '')
    with closing(hid.device()) as pad:
        pad.open(SONY, DUALSENSE)
        pad.set_nonblocking(1)
        with subprocess.Popen(['ssh', '-T', destination, command], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, bufsize=0) as ssh:
            try:
                while True:
                    request = ssh.stdout.read(1)
                    if not request:
                        if ssh.wait():
                            raise RuntimeError('SSH ended. Check the Jetson terminal output.')
                        return
                    if request != b'?':
                        raise RuntimeError('Unexpected SSH output. Check remote shell startup messages.')
                    state = latest(lambda: bytes(pad.read(128)) or None)
                    if state is None:
                        report = bytes(pad.read(128, 150))
                        state = decode(report)
                    if ssh.stdin.write(bytes(state)) != 4:
                        raise OSError('Could not send the full controller sample.')
            finally:
                ssh.stdin.close()
                try:
                    ssh.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    ssh.terminate()


def stop(*_):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description='DualSense knee and ankle bench control.')
    parser.add_argument('--live', action='store_true', help='Enable real servo outputs on the Jetson.')
    route = parser.add_mutually_exclusive_group()
    route.add_argument('--ssh', metavar='USER@JETSON', help='Read a pad on this PC and forward via SSH.')
    route.add_argument('--receiver', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.ssh:
        return bridge(args.ssh, args.live)
    if os.name != 'posix':
        raise RuntimeError('On the PC use --ssh USER@JETSON. Direct mode runs on Linux.')
    signal.signal(signal.SIGHUP, stop)
    signal.signal(signal.SIGTERM, stop)
    if args.receiver:
        with controller(args.live) as bus:
            control(from_pc, bus)
        return
    path = find_pad()
    say('DualSense found at ' + path)
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    except PermissionError:
        raise RuntimeError('Allow read access to this controller for this session with\n'
                           f'  sudo setfacl -m "u:$USER:r" {path}\n'
                           'Install the acl package if setfacl is missing.') from None
    try:
        with controller(args.live) as bus:
            control(lambda: read_pad(fd), bus)
    finally:
        os.close(fd)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        say('Session ended.')
    except ModuleNotFoundError as error:
        if error.name == 'hid':
            sys.exit('On the PC, run py -m pip install hidapi')
        if error.name == 'smbus':
            sys.exit('On the Jetson, run sudo apt install python3-smbus')
        raise
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        sys.exit(f'Stopped. {error}')
