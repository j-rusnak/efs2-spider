"""Spider Robot IMU bench check for the Step 13 folder (Python 3.6+).

    python3 imu_check13.py --bus 1
    python3 imu_check13.py --bus 1 --tilt
    python3 imu_check13.py --bus 1 still.csv --seconds 5

On a level support, keep the robot still through the first three seconds.
A check without --wake performs register reads only. The optional --wake can
temporarily clear SLEEP on the selected IMU. No commands address a PWM board.
Use the sensor's bus address (0x68 or 0x69), regardless of WHO_AM_I.

The 14-byte sensor burst and range fields follow the InvenSense MPU-6050
and MPU-6500 register maps, RM-MPU-6000A-00 and RM-MPU-6500A-00. An ID
match alone does not establish exact hardware identity or driver compatibility.
"""
import argparse
import math
import os
import struct
import time
from contextlib import contextmanager

from attitude11 import (Raw, Observer, calibrate, force_angles, mean, norm,
                        raw_units, write_raw)
from rigid import angles
from statics import number, require

MODELS = {0x68: 'MPU-6050', 0x70: 'MPU-6500'}
PWR, WHO, DATA = 0x6b, 0x75, 0x3b


def check_status(value, source):
    # Some Jetson SMBus bindings return negative errno instead of raising.
    if isinstance(value, int) and value < 0:
        raise OSError(-value, '{} at {}'.format(os.strerror(-value), source))


def read_reg(bus, address, reg):
    v = bus.read_byte_data(address, reg)
    src = 'IMU 0x{:02x} register 0x{:02x}'.format(address, reg)
    check_status(v, src)
    require(type(v) is int and 0 <= v <= 255, 'Invalid byte from ' + src)
    return v


def unpack14(data, t, ar, gr):
    check_status(data, 'IMU sensor burst')
    require(isinstance(data, (list, tuple, bytes, bytearray)) and len(data) == 14,
            'Incomplete sensor burst. Expected 14 bytes.')
    for byte in data:
        check_status(byte, 'IMU sensor burst')
        require(type(byte) is int and 0 <= byte <= 255, 'Invalid sensor byte')
    x, y, z, _, p, q, r = struct.unpack('>7h', bytes(data))
    return Raw(t, (x, y, z), (p, q, r), ar, gr)


def configuration(bus, address, hz, report=False):
    require(address in (0x68, 0x69), 'IMU address must be 0x68 or 0x69')
    def read(reg):
        return read_reg(bus, address, reg)
    who = read(WHO)
    require(who in MODELS, 'Unexpected WHO_AM_I 0x{:02x}. Stopping.'.format(who))
    require(read(WHO) == who, 'Unstable WHO_AM_I')
    pm, pm2 = read(PWR), read(0x6c)
    ac, gy, cfg, div = (read(reg) for reg in (0x1c, 0x1b, 0x1a, 0x19))
    if report:
        print('Address 0x{:02x}   WHO_AM_I 0x{:02x}   {} ID'.format(address, who, MODELS[who]))
        print('PWR_MGMT_1 0x{:02x}   PWR_MGMT_2 0x{:02x}   ACCEL_CONFIG 0x{:02x}   GYRO_CONFIG 0x{:02x}'.format(
              pm, pm2, ac, gy))
    invalid_clock = (pm & 7) >= (7 if who == 0x70 else 6)
    require(not (pm & 0xa0) and not invalid_clock and not (pm2 & 0x3f),
            'Reset, cycle mode, invalid clock or disabled axes. Check sensor settings.')
    require(who != 0x70 or not (pm & 0x10), 'Gyroscope is in standby.')
    require(not ((ac | gy) & 0xe0), 'An IMU self-test is active.')
    dlpf = cfg & 7
    if who == 0x68:
        require(dlpf != 7, 'Reserved MPU-6050 filter mode.')
        rate = (8000. if dlpf == 0 else 1000.) / (1 + div)
    else:
        # The 6500 divider applies to the filtered 1 kHz gyro path only.
        rate = (1000. / (1 + div) if (gy & 3) == 0 and 1 <= dlpf <= 6
                else 1000.)  # conservative upper bound for paired polling
    require(0 < number(hz, 'poll rate') <= min(1000., rate),
            'Polling exceeds the configured rate. Try a lower --hz.')
    return who, pm, pm2, ac, gy, cfg, div


@contextmanager
def opened(bus, address, hz, wake=False, report=False):
    conf = configuration(bus, address, hz, report)
    who, original, pm2, ac, gy, cfg, div = conf
    sleeping = bool(original & 0x40)
    require(not sleeping or wake,
            'IMU asleep. No registers changed. Add --wake for a temporary wake-up.')
    def set_power(value):
        result = bus.write_byte_data(address, PWR, value)
        check_status(result, 'IMU power management')
        require(read_reg(bus, address, PWR) == value, 'IMU power readback mismatch.')
    try:
        if sleeping:
            if report:
                print('Temporarily waking the IMU.', flush=True)
            set_power(original & ~0x40)
            time.sleep(.25)
        yield (2, 4, 8, 16)[(ac >> 3) & 3], (250, 500, 1000, 2000)[(gy >> 3) & 3]
        expected = (who, original & ~0x40, pm2, ac, gy, cfg, div)
        require(configuration(bus, address, hz) == expected, 'Sensor settings changed during sampling.')
    finally:
        if sleeping:
            set_power(original)
            if report:
                print('Original sleep setting restored.')


def poll(bus, address, ar, gr, hz, duration):
    first = None
    deadline = time.monotonic()
    while True:
        wait = deadline - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        a = time.monotonic()
        block = bus.read_i2c_block_data(address, DATA, 14)
        b = time.monotonic()
        midpoint = (a + b) * .5
        if first is None:
            first = midpoint
        t = midpoint - first
        yield unpack14(block, t, ar, gr)
        if t >= duration:
            return
        deadline += 1. / hz
        if deadline < b:
            deadline = b + 1. / hz


def triple(v):
    return '  '.join('{:+.3f}'.format(k) for k in v)


def stationary(samples):
    values = [raw_units(s) for s in samples]
    a, w = (mean(group) for group in zip(*values))
    print('{} samples in {:.2f} s'.format(len(samples), samples[-1].t))
    print('Acceleration XYZ (g)       {}    magnitude {:.3f} g'.format(triple(a), norm(a)))
    print('Mean gyro XYZ (deg/s)      ' + triple(map(math.degrees, w)))
    require(len({s.accel for s in samples}) > 1 and len({s.gyro for s in samples}) > 1,
            'A sensor stream never changed. Check for stale readings.')
    cal = calibrate(samples, seconds=samples[-1].t)
    roll, pitch = map(math.degrees, force_angles(cal.mean_force))
    print('Roll {:+.2f} deg   pitch {:+.2f} deg'.format(roll, pitch))
    if abs(roll) > 10 or abs(pitch) > 10:
        print('Check level and mounting. Expected +Z up on a level robot.')
    else:
        print('Stationary readings look plausible. Motion is still unverified.')
    return cal


def check(bus, args, ar, gr):
    print('Keep the robot level and still for 3 seconds.', flush=True)
    stream = poll(bus, args.address, ar, gr, args.hz, 13. if args.tilt else 3.)
    records = []
    for s in stream:
        records.append(s)
        if s.t >= 3.:
            break
    cal = stationary(records)
    if args.tilt:
        print('Gently tilt by hand for 10 seconds. +roll raises left, +pitch lowers nose.', flush=True)
        observer = Observer(cal)
        next_print = cal.start
        for s in stream:
            fix = observer.step(s)
            if s.t >= next_print:
                roll, pitch, _ = map(math.degrees, angles(fix.R))
                print('Roll {:+6.2f} deg   pitch {:+6.2f} deg'.format(roll, pitch), flush=True)
                next_print += .25


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument('output', nargs='?', help='Optional new raw Step 11 CSV instead of the stationary check')
    p.add_argument('--bus', required=True, type=int)
    p.add_argument('--address', type=lambda s: int(s, 0), choices=[0x68, 0x69], default=0x68)
    p.add_argument('--seconds', type=float, default=10., help='CSV duration')
    p.add_argument('--hz', type=float, help='Defaults to 50 Hz for checks and 100 Hz for CSV')
    p.add_argument('--wake', action='store_true', help='If asleep, temporarily clear only the IMU sleep bit')
    p.add_argument('--tilt', action='store_true', help='Show live roll and pitch after the still check')
    args = p.parse_args(argv)
    if args.hz is None:
        args.hz = 100. if args.output else 50.
    try:
        require(args.bus >= 0 and number(args.seconds, 'duration') > 0, 'Check bus and duration.')
        require(not (args.output and args.tilt), 'Use --tilt without a CSV filename.')
        require(args.output or args.hz >= 20, 'Use at least 20 Hz for the stationary test.')
        try:
            from smbus2 import SMBus
        except ImportError:
            from smbus import SMBus
        bus = SMBus(args.bus)
        try:
            with opened(bus, args.address, args.hz, args.wake, report=True) as (ar, gr):
                print('Ranges +/-{} g and +/-{} deg/s'.format(ar, gr))
                if args.output:
                    with open(args.output, 'x', encoding='utf-8', newline='') as fp:
                        write_raw(fp, poll(bus, args.address, ar, gr, args.hz, args.seconds))
                else:
                    check(bus, args, ar, gr)
        finally:
            bus.close()
    except ImportError:
        p.error('Install smbus2 or python3-smbus on the Jetson.')
    except (OSError, ValueError, OverflowError) as exc:
        p.error(str(exc))
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
