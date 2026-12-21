from contextlib import closing
from math import degrees, radians
from jetson12 import bus_open
from imu_check13 import opened, poll, read_reg, raw_units, mean, norm
from rigid import sub

with closing(bus_open(1)) as b, opened(b, 0x68, 50) as (ar, gr):
    print("CONFIG", hex(read_reg(b, 0x68, 0x1a)), "  Keep still for 9 seconds.")
    for n in range(1, 4):
        a, w = zip(*(raw_units(s) for s in poll(b, 0x68, ar, gr, 50, 3)))
        m = mean(w)
        residuals = [sub(v, m) for v in w]
        d = [norm(v) for v in residuals]
        hits = sum(x >= radians(2) for x in d)
        axes = [round(degrees(max(map(abs, axis))), 3) for axis in zip(*residuals)]
        print("Run {} | {:.3f} g | mean {:.3f} deg/s | peak {:.3f} deg/s | hits {}/{}".format(
            n, norm(mean(a)), degrees(norm(m)), degrees(max(d)), hits, len(d)))
        print("  Peak deviation by axis (X, Y, Z) in deg/s", axes, flush=True)
