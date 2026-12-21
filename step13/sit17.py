#!/usr/bin/env python3
"""Spider Robot, Step 17 v4. Find first body contact, one commanded mm at a time.

Put this file next to calibrate16.py (v3) and the Step 15 update. Python 3.6+.
  python3 sit17.py                       offline checks, planted then outward
  python3 sit17.py --extrapolate         preview the supported fixed-hip bench path
  python3 sit17.py --extrapolate --practice   rehearse on Bluetooth, no PWM
  python3 sit17.py --extrapolate --live  supported 1 mm taps using estimated scales
  python3 sit17.py --slide               offline checks, free radial foot motion
  python3 sit17.py --practice            wireless controls only
  python3 sit17.py --enter               enter existing measurements, no motion
  python3 sit17.py --teach               LIVE trim of one knee and one ankle
  python3 sit17.py --profile             record measured Step 15 clearance data
  python3 sit17.py --live                attended, supported contact test
  python3 sit17.py --csv my_servos.csv   use a complete Step 12 calibration
  python3 sit17.py --show                inspect the saved result, no hardware

During height control, only the left stick's vertical axis changes height.
Hold L1 after READY. A vertical tap commands one mm. Return that axis to
neutral before the next tap. Sideways input, the right stick and unrelated
buttons are ignored. Release L1 to finish. Circle, R1, q then Enter or
Ctrl+C cancels. Link loss and control faults still cut power.

One saved knee and one saved ankle in travel17.json are enough. Their signed
tick changes transfer to each joint's own Step 16 center. The two references
may come from different legs. Hips stay at their individual centers.
--extrapolate treats teaching angles as slope samples. On the adaptive
path the ankles may pass through center to move the feet outward. Use
only with a following support, a clear bench, freely sliding feet and
the centered hips pointing down their mount axes. Watch each tap.
This mode has a separate fixed-hip clearance test and never approves a
walking profile. Without it, the original measured-range checks apply.
Use --knee RM.k or --ankle LF.a to choose among multiple saved references.
In --teach or --enter, enter a measured vertical rise at the knee or an inward
horizontal displacement at the ankle in mm, or enter signed angles with a
deg suffix. Each is an independent one-sided linear fit to the saved zero.
The default holds the initial footprint as long as feasible, then spreads
all six feet by the same radial distance. --planted disallows sliding.
--slide keeps ankles centered and lets each foot travel outward. Use a level,
low-friction surface, lateral restraint and an independent adjustable catch.
All powered tests require independent support and an accessible power cutoff.
No automatic rise, ground detection, balance control or recovery from a stop.
A commanded mm is a geometric target. Only an external ruler measures height.
"""
import argparse
from contextlib import ExitStack, contextmanager
from collections import namedtuple
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import tempfile
import termios
import time

try:
    import calibrate16 as cal
    import leg_guard15 as guard
    import servo12
    import workspace
    from spider_math_hip import G, fk2, ik2
except ImportError as exc:
    sys.exit('Install beside the Step 15 files and calibrate16.py v3. ' + str(exc))

c, power = cal.c, cal.power
need, say = c.need, c.say
rad, deg = math.radians, math.degrees
HERE = Path(__file__).resolve().parent
TEACH = HERE / 'travel17.json'
SIT = HERE / 'sitting17.json'
H0 = G.dz + G.L2
X0 = G.L0 + G.L1
KEYS = tuple(servo12.keys())
# Half-cosine-like ease (quintic) within each tap. No clock-driven repeats.
STEPS, DT, SETTLE = 8, .050, .30
IDLE = .18
FIRE = .65


def digest(data):
    raw = json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(raw.encode('utf8')).hexdigest()


def read_json(path):
    need(path.is_file() and not path.is_symlink(), 'Check ' + path.name)
    return json.loads(path.read_text(encoding='utf8'), object_pairs_hook=c.unique)


def write_json(path, obj, previous=None):
    """Write a complete file or leave the old one intact. Preserve prior results."""
    blob = (json.dumps(obj, indent=2, sort_keys=True, allow_nan=False)+'\n').encode('utf8')
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), prefix='.'+path.name+'-')
    try:
        with os.fdopen(fd, 'wb') as f:
            f.write(blob)
            f.flush()
            os.fsync(f.fileno())
        if previous is None:
            os.link(tmp, str(path))  # atomic no-clobber
        else:
            need(read_json(path) == previous, 'File changed. No replacement.')
            if path == SIT:
                bak = str(path.with_name('sitting17-'+datetime.datetime.utcnow().strftime('%Y%m%d-%H%M%S-%f')+'.json'))
                os.link(str(path), bak)
                say('Prior sitting measurement preserved in', Path(bak).name)
            os.replace(tmp, str(path))
        d = os.open(str(path.parent), os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(d)
        finally:
            os.close(d)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
    need(read_json(path) == obj, 'Check saved data in '+str(path))


def centers(data):
    return {j: data['joints'][j]['zero_ticks'] for j in cal.ORDER}


def complete(data):
    missing = cal.remaining(data)
    need(not missing, 'Missing Step 16 centers for '+', '.join(missing))
    need(set(c.PINS) == {'.'.join(key) for key in KEYS} and len(KEYS) == 18,
         'Wrong robot layout.')


def moving(slide):
    return [j for j in cal.ORDER if j[-1] in ('k' if slide else 'ka')]


KINDS = {'k':'knee', 'a':'ankle'}
Calibration = namedtuple('Calibration','points channels sources')


def missing_types(rows,slide):
    return [kind for kind in ('k' if slide else 'ka')
            if not any(j.endswith('.'+kind) for j in rows)]


Motion = namedtuple('Motion','name k_max a_min')
BenchMotion = namedtuple('BenchMotion','name k_max a_min a_max')

# Bench assumptions, not measurements. The driver prescale is checked at 121.
# FEETECH FT6335M and DSservo DS3218 data sheets: 500..2500 us.
# Use the larger travel variants to limit command changes from each center.
# The nominal PCA9685 oscillator is 25 MHz. The +/-10% design allowance here
# is an assumption, not a specification or a measurement of these two boards.
OSC_MHZ = (22.5,27.5)
PULSE_US = (500.,2500.)
FULL_SWEEP = {'k':360.,'a':270.}
YAW_ALLOWANCE = 10.
RADIAL_RATE = 2.  # maximum planned mm of radial travel per mm down


def fixed_hip_clearance(profile):
    """Check all 15 pairs over the whole allowed k,a box without timing assumptions.

    Project onto each pair's hip-to-hip axis. If both mount directions
    point away from one another, nonnegative outward distances cannot
    reduce this separation. Bound possible inward projection for the
    entire lower link too, and include the lateral offset and radii.
    This result is conditional on the assembly dimensions and hip headings.
    """
    need(workspace.ESTIMATES_DEG=={'k':(-35.,70.),'a':(-30.,100.)},
         'Bench envelope needs the Step 15 knee and ankle ranges.')
    # For k in [-35,0], cos(k)>=cos(35) and sin(k+a)>=-sin(65).
    # For k in [0,70], cos(k)>=cos(70) and sin(k+a)>=-sin(30).
    # H, K and A have nonnegative radius. Interior link points are convex
    # combinations of endpoints. All angles in these comments are degrees.
    rmin = min(0., G.L0+G.L1*math.cos(rad(35))-G.L2*math.sin(rad(65)),
               G.L0+G.L1*math.cos(rad(70))-G.L2*math.sin(rad(30)))
    yaw = max(rad(YAW_ALLOWANCE),profile.errors[0])
    radius = max(profile.radii[0],profile.radii[1],profile.radii[2]+abs(G.dy))
    need(len(guard.LEGS)==6 and len(set(guard.LEGS))==6, 'Expected six legs.')
    nearest = float('inf')
    for i,leg in enumerate(guard.LEGS):
        x,y,_,heading = guard.MOUNTS[leg]
        for other in guard.LEGS[i+1:]:
            u,v,_,heading2 = guard.MOUNTS[other]
            bearing = math.atan2(y-v,x-u)
            gap = math.hypot(x-u,y-v)-2.*radius
            for diff in (heading-bearing, heading2-bearing-math.pi):
                angle = math.acos(math.cos(diff))
                need(angle+yaw < math.pi/2.,
                     'The centered hip sectors converge for '+leg+' and '+other+'.')
                gap += rmin*math.cos(max(0.,angle-yaw))
            need(math.isfinite(gap) and gap>profile.gap+guard.EPS,
                 'Fixed-hip bench clearance fails for '+leg+' and '+other+'.')
            nearest = min(nearest,gap)
    return nearest


class Bench:
    """Fixed-hip bench only. The example profile stays unverified throughout."""
    def __init__(self,name,profile,zero,points,limits):
        need(name in ('adaptive','planted','radial-slide') and zero and
             set(points)==set(moving(name=='radial-slide')), 'Incomplete bench references.')
        self.gap = fixed_hip_clearance(profile)
        self.zero = zero
        self.bounds = {}
        short = (c.P+1)/OSC_MHZ[1]
        long = (c.P+1)/OSC_MHZ[0]
        left,right = math.ceil(PULSE_US[0]/short),math.floor(PULSE_US[1]/long)
        k_hi,a_lo,a_hi = 90.,-90.,100.
        for j,z in zero.items():
            need(left<=z<=right, j+' center lies outside the bench pulse envelope.')
            if j not in points:
                self.bounds[j]=(z,z)
                continue
            angle,t = points[j]
            slope = angle/(t-z)
            need(math.isfinite(slope) and slope<0., 'Expected a negative slope for '+j)
            kind = j[-1]
            idx = workspace.JOINTS.index(kind)
            lo,hi = map(deg,limits[j[:2],kind])
            margin = deg(profile.errors[idx])
            # Intersect the teach-line estimate and the high-travel variant.
            # This bounds ticks. It does not substitute the data sheet slope
            # for the installed servo's measured slope when planning angles.
            fast = max(abs(slope),FULL_SWEEP[kind]*long/(PULSE_US[1]-PULSE_US[0]))
            lower = max(left,z-math.floor((hi-margin)/fast))
            upper = min(right,z+math.floor((-lo-margin)/fast))
            need(lower<z<=upper, 'No positive travel for '+j)
            if kind=='k':
                upper=z
                k_hi=min(k_hi,(lower-z)*slope)
            else:
                need(upper>z, 'No inward ankle travel for '+j)
                a_lo=max(a_lo,(upper-z)*slope)
                a_hi=min(a_hi,(lower-z)*slope)
            self.bounds[j]=(lower,upper)
        if name=='radial-slide':
            a_lo=a_hi=0.
        elif name=='planted':
            a_hi=0.
        self.path=BenchMotion(name,rad(k_hi),rad(a_lo),rad(a_hi))
        need(name!='adaptive' or eased_radius(0.,self.path.k_max)<=X0+1.e-8,
             'Knee scale would require an abrupt initial spread. Check reference units.')

    def check(self,counts):
        need(set(counts)==set(self.bounds),'Incomplete bench pose.')
        for j,(low,high) in self.bounds.items():
            t=counts[j]
            need(cal.pulse_count(t) and low<=t<=high, j+' exceeds bench pulse travel.')
            if j.endswith('.h'):
                need(t==self.zero[j], 'Hip must remain centered for this test.')


def eased_radius(drop,k_max):
    """Avoid a sudden outward jump where the knee reaches its tick limit.

    For a fixed knee, the ankle describes a circle. Replace the steep
    initial portion of that circle's radial reach with its tangent of
    slope RADIAL_RATE, using the planted solution until it meets the line.
    """
    m = RADIAL_RATE
    scale = math.hypot(1.,m)
    junction = G.L2*(1.-m/scale)+G.L1*math.sin(k_max)
    if drop>=junction:
        return X0
    tangent = G.L0+G.L1*math.cos(k_max)+G.L2/scale+m*(drop-junction)
    return max(X0,tangent)


def motion(name,limits,profile,zero,points):
    """Shared command range. Reserve tracking uncertainty and half a tick."""
    high, low = math.pi/2, -math.pi/2
    for leg in guard.LEGS:
        for joint in ('k','a'):
            j = leg+'.'+joint
            endpoint = quant = None
            if j in points:
                d,t = points[j]
                endpoint = rad(d)
                quant = abs(endpoint/(t-zero[j]))/2.
            margin = profile.errors[workspace.JOINTS.index(joint)] + (quant or 0.)
            if joint=='k':
                high = min(high,limits[leg,joint][1]-margin)
                if endpoint is not None:
                    high = min(high,endpoint)
            else:
                low = max(low,limits[leg,joint][0]+margin)
                if endpoint is not None:
                    low = max(low,endpoint)
    if name=='radial-slide':
        low = 0.
    need(high>0 and low<=0,'No common travel after tracking and rounding allowances.')
    return Motion(name, high, low)


def angles(drop, path):
    """Keep H vertical over level ground. Limit radial speed on the bench.

    At a given v = H - dz, x - L0 is the positive square root of
    L1^2 + L2^2 + 2 L1 L2 sin(a) - v^2. Increasing a from the planted
    solution spreads the feet. The minimum permissible a comes from the
    ankle limit and from cos(k_max+a) = (v + L1 sin(k_max)) / L2.
    The outward branch has k+a >= 0. The knee follows from v = B cos k
    - A sin k. No axis-dependent branching by leg and no jumps in height.
    """
    need(0 <= drop <= G.L2, 'Beyond the knee-pivot ground plane.')
    if drop == 0:
        return 0., 0.
    bench = isinstance(path,BenchMotion)
    a_max = path.a_max if bench else 0.
    x_goal = eased_radius(drop,path.k_max) if bench and path.name=='adaptive' else X0
    k, a = ik2(x_goal, drop-H0)
    if path.name != 'planted':
        v = G.L2-drop
        knee_bound = math.acos(min(1., (v+G.L1*math.sin(path.k_max))/G.L2))-path.k_max
        a = max(a,path.a_min,knee_bound)
        need(a<=a_max+1.e-10, 'At the supported bench travel envelope.' if bench else
             'Further descent would need more measured knee travel or positive ankle travel.')
        a = min(a,a_max)
        A, B = G.L1+G.L2*math.sin(a), G.L2*math.cos(a)
        k = math.atan2(B,A)-math.asin(v/math.hypot(A,B))
    need(k<=path.k_max+1.e-10 and a>=path.a_min-1.e-10,
         'The fixed footprint would exceed measured or guarded joint travel.')
    x, z = fk2(k, a)
    need(abs(z+H0-drop) < 1.e-7 and x>=X0-1.e-7 and
         (path.name!='planted' or abs(x-X0)<1.e-7), 'Foot reconstruction failed.')
    need(k>=0 and a<=a_max+1.e-10 and k+a>=-1.e-9, 'Unexpected angle branch.')
    return k,a


def path_label(args):
    if args.slide:
        return 'radial-slide'
    return 'planted' if args.planted else 'adaptive'


def outward(n,path):
    return max(0.,fk2(*angles(n,path))[0]-X0)


def description(n, path):
    k, a = angles(n, path)
    return ('drop {:3d} mm | model hip height {:7.3f} mm | k {:+.2f} a {:+.2f} deg'
            ' | foot outward {:.1f} mm').format(n, H0-n, deg(k), deg(a), max(0.,fk2(k, a)[0]-X0))


def check_point(j, row, zero):
    need(isinstance(row, dict) and set(row) == {'angle_deg','ticks'}, 'Bad teaching row for '+j)
    d, n = row['angle_deg'], row['ticks']
    need(j in moving(False) and type(d) in (float,int) and math.isfinite(d)
         and (0 < d <= 70 if j.endswith('.k') else -30 <= d < 0),
         'Use measured knee rise in (0,70] deg or inward ankle in [-30,0) deg.')
    need(cal.pulse_count(n) and (n-zero)*d < 0,
         j+' should use fewer ticks for knee rise or more ticks for inward ankle travel.')
    need(abs(d/(n-zero))<=1., j+' entry implies over 1 degree per tick. Recheck the side view and units.')


def taught(data):
    complete(data)
    if not os.path.lexists(str(TEACH)):
        return None
    obj = read_json(TEACH)
    need(obj.get('schema') == 'spider.travel17.1' and obj.get('pinout_sha256') == digest(data),
         'Teaching data differ from current centers. Archive travel17.json and measure again.')
    need(type(obj.get('points')) is dict, 'Check travel17.json.')
    for j, point in obj['points'].items():
        need(j in moving(False), 'Unknown teaching joint.')
        check_point(j, point, centers(data)[j])
    return obj


def shared_points(args, rows, zero):
    """Expand reference deltas in memory. Keep measured rows and zero ticks untouched."""
    missing = missing_types(rows,args.slide)
    need(not missing, 'Need '+ ' and '.join('one '+KINDS[k] for k in missing)+
         ' measurement. Use --enter for existing readings or --teach to take them.')
    points, sources = {}, {}
    for kind in ('k' if args.slide else 'ka'):
        group = [j for j in moving(args.slide) if j[-1]==kind]
        saved = [j for j in group if j in rows]
        chosen = getattr(args,KINDS[kind],None)
        if chosen:
            need(chosen in saved, 'No saved '+KINDS[kind]+' for '+chosen+'. Available '+', '.join(saved))
        elif len(saved)==1:
            chosen = saved[0]
        elif len(saved)!=len(group):
            raise ValueError('Multiple '+KINDS[kind]+' references. Select one with --'+
                             KINDS[kind]+' '+saved[0]+' or choose from '+', '.join(saved)+'.')
        # With a complete legacy table and no override, retain individual measurements.
        for j in group:
            src = chosen or j
            row = rows[src]
            delta = row['ticks']-zero[src]
            endpoint = zero[j]+delta
            need(cal.pulse_count(endpoint),
                 j+' cannot represent the tick change from '+src+' at its own zero.')
            points[j] = (row['angle_deg'],endpoint)
            sources[j] = src
    return Calibration(points,None,sources)


def mappings(args, data):
    """Use the signed scale for the measured side. Never borrow an absolute PWM count."""
    complete(data)
    z = centers(data)
    if args.csv:
        channels = servo12.load(args.csv)
        points = {}
        for key, s in channels.items():
            j = '.'.join(key)
            need((s.address,s.channel) == c.PINS[j] and s.zero == z[j] and s.prescale == c.P,
                 j+' CSV pin, prescale or center disagrees with Step 16.')
            if j in moving(args.slide):
                d, t = (s.hi, s.right) if j[-1] == 'k' else (s.lo, s.left)
                need((t-s.zero)*d < 0, j+' CSV polarity conflicts with your measured negative slope.')
                points[j] = (d,t)
        return Calibration(points,channels,{j:j for j in points})
    obj = taught(data)
    return shared_points(args,obj['points'] if obj else {},z)


class Plan:
    """Precompute both directions including rounded ticks and interval envelopes."""
    def __init__(self, name, profile, data=None, maps=None, extrapolate=False):
        self.profile = profile
        self.zero = centers(data) if data else None
        self.points, self.csv = maps[:2] if maps else ({}, None)
        self.sources = getattr(maps,'sources',{})
        self.shared = {src for j,src in self.sources.items() if j!=src}
        self.limits = workspace.estimates()
        if self.csv:
            for key, ch in self.csv.items():
                lo, hi = self.limits[key]
                self.limits[key] = max(lo,rad(ch.lo)), min(hi,rad(ch.hi))
        if self.zero:
            need(all(abs(d/(t-self.zero[j]))<=1. for j,(d,t) in self.points.items()),
                 'An angle scale exceeds 1 degree per tick. Check units before a 1 mm trial.')
        self.bench = None
        if extrapolate:
            need(not self.csv,'A Step 12 CSV defines usable endpoints and cannot be extrapolated.')
            self.bench=Bench(name,profile,self.zero,self.points,self.limits)
        self.path = self.bench.path if self.bench else motion(
            name,self.limits,profile,self.zero,self.points)
        self.guard = guard.Guard(profile)
        self.frames, self.taps = {}, []
        self.worst_z, self.worst_x = 0., 0.
        self.end = 'The knee pivot would reach the ground plane.'
        prev = self.frame(0.)
        self.sweep(prev, prev)
        self.frames[0] = prev[2]
        for n in range(1, int(G.L2)+1):
            try:
                if self.bench:
                    dx = outward(n,self.path)-outward(n-1,self.path)
                    need(-1.e-7<=dx<=RADIAL_RATE+1.e-7,'Abrupt radial change. Check the scales.')
                tap = [prev]
                last_d = n-1.
                for i in range(1, STEPS+1):
                    u = i/float(STEPS)
                    d = (n-1) + u**3*(10.+u*(-15.+6.*u))
                    self.extend(tap,last_d,d,self.frame(d))
                    last_d = d
                # Cover the entire tap, including any ankle reversal inside it.
                self.envelope(tap)
                self.check_rates(tap)
            except ValueError as e:
                self.end = str(e)
                break
            self.taps.append(tuple(p[2] for p in tap))
            prev = tap[-1]
            self.frames[n] = prev[2]
        self.last = len(self.taps)
        if self.zero:
            need(self.frames[0] == self.zero, 'First frame differs from the saved centers.')

    def extend(self, tap, start, end, dest, depth=0):
        # Subdivide abrupt radial changes at a range boundary. Each hardware
        # update changes every pulse by at most one count. Never jump to a
        # later sample to catch up if execution slows.
        src = tap[-1]
        delta = abs(outward(end,self.path)-outward(start,self.path))
        multi = self.zero and any(abs(src[2][j]-dest[2][j])>1 for j in self.zero)
        if delta > .6 or multi:
            need(depth<20,'Transition too sharp. Check measured angles and tick scales.')
            mid = .5*(start+end)
            self.extend(tap,start,mid,self.frame(mid),depth+1)
            self.extend(tap,mid,end,dest,depth+1)
        else:
            self.sweep(src,dest)
            tap.append(dest)

    def envelope(self,tap):
        lo = {key:min(p[t][key] for p in tap for t in (0,1)) for key in KEYS}
        hi = {key:max(p[t][key] for p in tap for t in (0,1)) for key in KEYS}
        self.guard.check(guard.packed(lo),guard.packed(hi),self.limits)

    def projected(self,n):
        if self.zero is None:
            return None
        ticks = self.frames[n]
        heights = {}
        for leg in guard.LEGS:
            q = []
            for joint in 'ka':
                j = leg+'.'+joint
                if j not in self.points:
                    q.append(0.)
                else:
                    d,t = self.points[j]
                    q.append(rad(d*(ticks[j]-self.zero[j])/(t-self.zero[j])))
            heights[leg] = -fk2(*q)[1]
        return heights

    def frame(self, drop):
        k, a = angles(drop, self.path)
        q = {(l,j):{'h':0., 'k':k, 'a':a}[j] for l,j in KEYS}
        if not self.zero:
            return q, q, None
        ticks, actual = dict(self.zero), dict.fromkeys(KEYS, 0.)
        for j, (angle, n) in self.points.items():
            key = tuple(j.split('.'))
            frac = deg(q[key])/angle
            if not self.bench:
                need(0. <= frac <= 1.+1.e-10, j+' reaches its measured calibration range.')
            z = self.zero[j]
            # Round the offset once for a shared type. Rounding absolute counts
            # at a half tick can otherwise disagree across odd and even centers.
            if self.bench or self.sources.get(j) in self.shared:
                t = z+round((n-z)*frac)
            else:
                t = round(z+(n-z)*frac)
            need(cal.pulse_count(t) and (self.bench is not None or min(z,n) <= t <= max(z,n)),
                 'Invalid count for '+j)
            ticks[j] = t
            actual[key] = rad(angle*(t-z)/(n-z))
        if self.bench:
            self.bench.check(ticks)
        for l in guard.LEGS:
            x,z = fk2(actual[l,'k'],actual[l,'a'])
            self.worst_z = max(self.worst_z,abs(z+H0-drop))
            self.worst_x = max(self.worst_x,abs(x-fk2(k,a)[0]))
        return q, actual, ticks

    def sweep(self, p, q):
        lo,hi = guard.span(p[0],q[0],p[1],q[1])
        self.guard.check(lo,hi,self.limits)

    def check_rates(self, tap):
        if not self.csv:
            return
        for key, ch in self.csv.items():
            ds = [deg(f[0][key]) for f in tap]
            rates = [0.]+[(y-x)/DT for x,y in zip(ds,ds[1:])]+[0.]
            acc = [abs(y-x)/DT for x,y in zip(rates,rates[1:])]
            need(max(map(abs,rates)) <= ch.speed+1.e-8 and max(acc) <= ch.accel+1.e-8,
                 '.'.join(key)+' reference exceeds the CSV rate limits.')

    def route(self, n, target):
        need(0 <= target <= self.last and abs(n-target) == 1, 'Invalid step.')
        ramp = self.taps[min(n,target)]
        return ramp[1:] if target>n else ramp[-2::-1]

    def report(self):
        for src in sorted(self.shared,key=lambda j:cal.ORDER.index(j)):
            d,t = self.points[src]
            say('SHARED {} | {} | {:+.4f} ticks/deg | {:+d} ticks at {:+.3f} deg'.format(
                KINDS[src[-1]],src,(t-self.zero[src])/d,t-self.zero[src],d))
        if self.shared:
            say('Using individual centers. Shared scales are estimates for the other servos.')
            say('Check the first small movement under support. Stop for uneven or reversed motion.')
        if self.bench:
            say('SUPPORTED BENCH | References set slopes. All travel beyond these samples is estimated.')
            say('Hips held at zero. All 15 pairs checked. Conditional gap >= {:.2f} mm.'.format(self.bench.gap))
            say('Bench command range | k 0 to {:.2f} deg, a {:.2f} to {:.2f} deg'.format(
                deg(self.path.k_max),deg(self.path.a_min),deg(self.path.a_max)))
            say('Assumes centered headings within 10 deg, modeled pivots, widths and travel.')
            say('Clock assumption 22.5 to 27.5 MHz. No shaft angle or floor sensor.')
            say('Check A above K with a fixed side ruler. If motion differs, stop immediately.')
            if self.last>=5:
                say('At 5 mm drop expect A about {:.1f} mm above K.'.format(
                    G.L1*math.sin(angles(5,self.path)[0])))
        say('Path', self.path.name, '| hip pivot height above the foot plane')
        say(description(0,self.path))
        transition = next((n for n in range(1,self.last+1) if outward(n,self.path)>.00001),None)
        if transition is not None:
            say('First step with outward travel |',description(transition,self.path))
        say(description(self.last,self.path))
        if self.bench:
            cross = next((n for n in range(1,self.last+1) if angles(n,self.path)[1]>0.),None)
            if cross is not None:
                say('First positive ankle target at drop',cross,'mm. This direction is extrapolated across center.')
            say('Allow at least {:.0f} mm of free radial movement per foot plus physical clearance.'.format(
                math.ceil(max(outward(n,self.path) for n in self.frames))))
        say('First excluded step', self.last+1, 'mm |', self.end)
        say(self.guard.report())
        if self.zero:
            say('Tick rounding alone | model errors up to {:.2f} mm vertical and {:.2f} mm radial.'.format(
                self.worst_z,self.worst_x))
        say('This limit is not evidence of contact. Stop at first touch or resistance.')


def record_profile(fd):
    """Use Step 15's exact profile format. No new preset for unmeasured errors."""
    path = guard.PROFILE
    old = read_json(path) if os.path.lexists(str(path)) else None
    obj = guard.template()
    say('OFFLINE. Only proceed with measured values. Enter without a value cancels.')
    say('Verify hip pivots, mount angles and dimensions in mm against the assembled robot.')
    say(json.dumps(guard.layout(),indent=2))
    say('Include hardware and cables. Use worst-case radius from each link centerline.')
    say('Step 15 uses at least 35 mm radius and at least 5 mm additional gap.')
    def triple(question):
        values = cal.prompt(fd, question).split()
        need(len(values)==3, 'Expected three measurements. Nothing changed.')
        return [float(x) for x in values]
    rr = triple('Max radii in mm for H-K K-A A-foot, separated by spaces')
    need(min(rr)>0 and all(math.isfinite(x) for x in rr), 'Invalid radii.')
    rr = [max(guard.HALF_WIDTH, x) for x in rr]
    say('Include angle calibration error, play, load, lag and overshoot across the legs.')
    say('Tick rounding is checked separately. If unknown, cancel and use practice.')
    ee = triple('Verified upper error bounds in degrees for h k a, separated by spaces')
    gap = float(cal.prompt(fd,'Extra surface gap in mm (minimum 5)'))
    p = guard.profile(rr,gap,ee,True)
    neutral = {l:(0.,0.,0.) for l in guard.LEGS}
    guard.Guard(p).check(neutral,neutral,workspace.estimates())
    obj.update(radii_mm=rr,min_gap_mm=gap,tracking_error_deg=ee,verified_on_assembly=True)
    say(guard.describe(p))
    need(cal.prompt(fd, 'Type verified only if the geometry and error bounds are measured')=='verified',
         'No profile saved.')
    if old is not None:
        need(cal.prompt(fd, 'Type replace to replace the existing Step 15 profile')=='replace',
             'No profile saved.')
        bak = path.with_name('clearance15-before-'+datetime.datetime.utcnow().strftime('%Y%m%d-%H%M%S-%f')+'.json')
        os.link(str(path),str(bak))
    write_json(path,obj,old)
    say('Saved',path.name)


def teaching_angle(j, text):
    s = text.strip().lower()
    if s.endswith('deg'):
        return float(s[:-3])
    if j.endswith('.a'):
        # When K-A is horizontal the inward component from A to EE is -L2 sin(a).
        inward = float(s[:-2] if s.endswith('mm') else s)
        need(0 < inward < G.L2, 'Enter a positive inward distance in mm or a negative angle ending in deg.')
        return -deg(math.asin(inward/G.L2))
    # For a level body, z_A - z_K is L1 sin(k). No assumption about foot pose.
    rise = float(s[:-2] if s.endswith('mm') else s)
    need(0 < rise < G.L1,'Enter positive vertical rise of the A pivot above K in mm.')
    return deg(math.asin(rise/G.L1))


def measurement(fd,j,first,final):
    need(cal.pulse_count(final) and (final < first if j[-1]=='k' else final > first),
         'Invalid tick, wrong direction or no movement. No point saved for '+j)
    ask = ('Observed A above K in mm, or signed angle with deg suffix' if j[-1]=='k'
           else 'Observed EE inward from A in positive mm, or negative angle with deg suffix')
    ans = cal.prompt(fd,ask+' (Enter discards)')
    if not ans:
        return None
    angle = teaching_angle(j,ans)
    point = dict(angle_deg=angle,ticks=final)
    check_point(j,point,first)
    say('{} | {} -> {} ticks | {:+.3f} deg | {:+.4f} ticks/deg'.format(
        j,first,final,angle,(final-first)/angle))
    token = 'save '+str(final)
    if cal.prompt(fd, 'If correct type "'+token+'", otherwise Enter') == token:
        return point
    return None


def save_point(data,old,j,point):
    need(cal.read(True)==data, 'Centers changed. No measurement saved.')
    obj = old or {'schema':'spider.travel17.1','pinout_sha256':digest(data),'points':{}}
    rows = dict(obj['points'])
    rows[j] = point
    new = dict(obj,points=rows)
    write_json(TEACH,new,old)
    say('Saved',j,'in',TEACH.name,'| centers unchanged.')
    return new


def enter(args,data,fd):
    """Record existing observations without opening the pad, relays or I2C."""
    old = taught(data)
    kinds = missing_types(old['points'] if old else {},args.slide)
    say('OFFLINE | Record existing readings. No motor or controller access.')
    if not kinds:
        say('References already present. Run python3 sit17.py to see the scales.')
        return
    for kind in kinds:
        choices = [j for j in moving(args.slide) if j[-1]==kind]
        text = cal.prompt(fd,'Measured '+KINDS[kind]+' ('+', '.join(choices)+') or Enter to quit')
        if not text:
            return
        j = text[:2].upper()+text[2:].lower()
        if len(j)==2:
            j += '.'+kind
        need(j in choices,'Unknown '+KINDS[kind]+' reference.')
        first = centers(data)[j]
        say(j,'drawing zero',first,'ticks.')
        value = cal.prompt(fd,'Absolute tick count at the measured position, or Enter to quit')
        if not value:
            return
        point = measurement(fd,j,first,int(value))
        if point is not None:
            old = save_point(data,old,j,point)


def teach(args,data,fd):
    old = taught(data)
    rows = old['points'] if old else {}
    jobs = args.teach or [next(j for j in cal.ORDER if j[-1]==kind)
                          for kind in missing_types(rows,args.slide)]
    need(len(set(jobs)) == len(jobs) and set(jobs) <= set(moving(args.slide)),
         'Name a knee such as RM.k, or omit --slide to teach ankles too.')
    if not jobs:
        say('One reference per moving joint type is already saved. No hardware opened.')
        say('Run python3 sit17.py to see the scales. To redo one, name it after --teach.')
        return
    say('LIVE TEACH | Only one joint gets PWM. No center will be changed.')
    say('Secure the chassis level. Unload the joint, support all other links and keep clear.')
    say('Use a fixed ruler or side photo square to the joint. Record the position WHILE held.')
    say('Use a freely reachable point covering the intended motion, never a hard stop.')
    say('Use centered start support for each joint. Release for any interference or strain.')
    say('Teaching order', ' '.join(jobs))
    with cal.station(True,fd) as (bus,gpio):
        for j in jobs:
            first = centers(data)[j]
            say('\n',j,'starts at saved zero',first,'ticks.')
            if j.endswith('.k'):
                say('Tap LEFT for fewer ticks to raise the ankle pivot A above K.')
                say('Measure vertical height of A minus height of K, center to center.')
                say('For reference only, 30, 45, 55 deg give rises of {:.1f}, {:.1f}, {:.1f} mm.'.format(
                    *(G.L1*math.sin(rad(a)) for a in (30,45,55))))
            else:
                say('Tap RIGHT for more ticks. Bring the foot inward, keeping K-A supported horizontal.')
                say('In side view measure how far EE is INWARD from a plumb line through A.')
                say('Enter that horizontal distance as positive mm or a negative angle ending in deg.')
                say('Use the modeled foot point EE. 10 and 20 deg inward give {:.1f} and {:.1f} mm.'.format(
                    *(G.L2*math.sin(rad(a)) for a in (10,20))))
            say('Confirm motion on the first tap. Stop if reversed. Release L1 after taking the reading.')
            token = 'arm '+j+' '+str(first)
            ans = cal.prompt(fd, 'If clear type "'+token+'", skip, or q')
            if ans == 'skip':
                continue
            if ans in ('q',''):
                break
            need(ans == token,'Arm text did not match.')
            final = cal.trim(fd,bus,gpio,args,data,j,first)
            say(j,'commanded',final,'ticks at release.')
            point = measurement(fd,j,first,final)
            if point is None:
                continue
            c.verify(bus,report=False)
            old = save_point(data,old,j,point)
    say('One-sided linear interpolation only. Check intermediate angles and error under support.')


def packets(counts):
    """Each register burst covers one populated group. Channel zero is unused."""
    need(set(counts)==set(c.PINS), 'Incomplete frame.')
    result = []
    for addr, joints in [(0x40,'k'),(0x41,'a'),(0x41,'h')]:
        block = []
        start = 7 if joints=='h' else 1
        for i,l in enumerate(('LF','RF','LM','RM','LR','RR')):
            j = l+'.'+joints
            t = counts[j]
            need(c.PINS[j] == (addr,start+i) and cal.pulse_count(t), 'Bad pin or width for '+j)
            block.extend((0,0,t&255,t>>8))
        result.append((addr,6+4*start,block))
    return result


class Output:
    """One owner. CPU writes to multiple PCAs are sequential, not atomic."""
    def __init__(self,bus,plan):
        self.bus, self.plan = bus,plan
        self.current = None
        self.started = False
        self.index = 0
        self.unused = [(a,9+4*i) for a in c.BOARDS for i in range(16)
                       if (a,i) not in c.PINS.values()]

    def mode(self,a):
        x,y,p = c.modes(self.bus,a)
        need((x&0x7f,y,p)==(0x20,4,c.P), 'Board configuration changed at '+hex(a))

    def check(self,packet):
        a,r,b = packet
        need(list(self.bus.read_i2c_block_data(a,r,len(b))) == b,
             'PWM readback mismatch at '+hex(a)+' register '+hex(r))

    def send(self,counts):
        if self.bus is None:
            return
        need(counts is not None and (self.current or counts==self.plan.zero),
             'First output must use all 18 measured centers.')
        if self.plan.bench:
            self.plan.bench.check(counts)
        blocks = packets(counts)
        for i,packet in enumerate(blocks):
            if self.current and packet == self.current[i]:
                continue
            a,r,b = packet
            if self.current:
                before = self.current[i][2]
                for off in range(2,len(b),4):
                    diff = (b[off]-before[off])+256*(b[off+1]-before[off+1])
                    need(abs(diff)<=1,'Unexpected PWM jump.')
            self.mode(a)
            self.started = True
            self.bus.send(a,r,b)
            self.check(packet)
        self.current = blocks

    def audit(self):
        if self.bus is None:
            return
        i = self.index
        self.check(self.current[i%3])
        self.mode(c.BOARDS[i%2])
        a,r = self.unused[i%len(self.unused)]
        need(self.bus.read_byte_data(a,r)&16, 'An unused output became active.')
        self.index += 1

    def confirm(self,n):
        need(self.current == packets(self.plan.frames[n]), 'Incomplete terminal pose.')
        for packet in self.current:
            self.check(packet)
        for a in c.BOARDS:
            self.mode(a)
        for a,r in self.unused:
            need(self.bus.read_byte_data(a,r)&16, 'Unexpected PWM outside the 18 joints.')

    def close(self):
        if not self.started:
            return
        failed = []
        for a in c.BOARDS:
            try:
                self.bus.write_byte_data(a,0xfd,16)
            except BaseException:
                failed.append(hex(a))
        try:
            c.verify(self.bus,report=False)
            need(not failed, 'Write failed at '+str(failed))
        except BaseException as exc:
            raise RuntimeError('CUT POWER. PWM shutdown could not be verified.') from exc


class Operator:
    def __init__(self,pad,fd):
        self.pad,self.fd = pad,fd
        self.key = pad.profile['buttons']['L1']

    def sample(self):
        start = time.monotonic()
        s = self.pad.get()
        need(not s.stop and not s.pose, 'Circle or R1 stop. Nothing saved.')
        need(math.isfinite(s.ly) and abs(s.ly)<=1.001, 'Bad vertical stick reading.')
        if select.select([self.fd],[],[],0)[0]:
            line = os.read(self.fd,1024)
            need(line and line.strip().lower()!=b'q','Terminal stop. Nothing saved.')
        need(time.monotonic()-start<.020,'Slow controller poll.')
        return s

    def check_hold(self):
        s = self.sample()
        # No stick command is accepted until the stand pose settles and LY
        # returns to neutral. A latched L1 release must still cut power.
        need(s.hold and self.key in self.pad.raw_keys,'L1 released during relay start.')


def operate(op,out):
    """A fresh L1 starts the run. No timed jogging or catch-up after a delay."""
    bus,plan = out.bus,out.plan
    unit = bus.supply if bus is not None else None
    active = ready = tap_ok = False
    previous = neutral = None
    n = 0
    route = None
    while True:
        now = time.monotonic()
        need(previous is None or 0 <= now-previous < .040, 'Controller poll gap reached 40 ms.')
        previous = now
        s = op.sample()
        # A rapid release/repress sets s.hold False even if L1 is down again.
        # Only use that physical key for the consistency and release checks.
        l1_down = op.key in op.pad.raw_keys
        quiet = abs(s.ly) < IDLE
        if not active:
            if not quiet or l1_down != s.hold or (s.hold and not ready):
                ready,neutral = False,None
            elif not s.hold:
                if neutral is None:
                    neutral = now
                elif not ready and now-neutral >= .35:
                    ready = True
                    say('READY | Keep the left stick vertically centered and hold L1.')
            else:
                if unit:
                    c.verify(bus,report=False)
                    unit.enable(op.check_hold,time)
                    op.check_hold()
                    unit.beat()
                previous = now = time.monotonic()
                out.send(plan.frames[0])
                active = True
                stable = time.monotonic()+.8
                say('STAND | 18 centers requested. Keep L1 held and wait for STEP READY.')
        elif not s.hold:
            # The caller immediately commands both relays LOW, even on a mid-step release.
            if l1_down or not quiet or route is not None or now < stable or n==0:
                return None
            return n
        else:
            need(l1_down, 'Interrupted L1 hold.')
            if unit:
                unit.beat()
            if route is not None and now >= due:
                out.send(route[pos])
                pos += 1
                due = time.monotonic()+DT
                if pos==len(route):
                    same = plan.zero and plan.frames[n]==plan.frames[target]
                    n = target
                    route = None
                    stable = time.monotonic()+SETTLE
                    say('TARGET |',description(n,plan.path))
                    if plan.bench and n in (1,5,10):
                        rise=G.L1*math.sin(angles(n,plan.path)[0])
                        say('CHECK | Expect A about {:.1f} mm above K. Stop for a mismatch.'.format(rise))
                    if same:
                        say('Same rounded PWM counts. No new shaft motion requested.')
            else:
                out.audit()
            if route is None and now>=stable:
                if not tap_ok and quiet:
                    tap_ok = True
                    if plan.bench and n<plan.last:
                        if outward(n,plan.path)<=1.e-5<outward(n+1,plan.path):
                            say('Next DOWN starts foot spreading. Verify all six feet can slide freely.')
                        if angles(n,plan.path)[1]<=0.<angles(n+1,plan.path)[1]:
                            say('Next DOWN moves ankles outward past zero. Watch the first step closely.')
                    say('STEP READY | down lowers, up raises. Release L1 to finish.')
                elif tap_ok and abs(s.ly)>=FIRE:
                    tap_ok = False
                    target = n+(1 if s.ly>0 else -1)
                    if 0<=target<=plan.last:
                        route = plan.route(n,target)
                        pos,due = 0,time.monotonic()
                    else:
                        say('Holding',n,'mm |',plan.end if target>n else 'Already standing.')
        elapsed = time.monotonic()-now
        need(0<=elapsed<.040, 'Session delay reached 40 ms.')
        time.sleep(max(0.,.012-elapsed))


def run_pad(args,fd,plan,bus,unchanged):
    with ExitStack() as stack:
        pad = cal.InspectionPad(stack,args.device)
        op = Operator(pad,fd)
        if bus:
            unchanged()
            c.verify(bus,report=False)
        say('Step 17 v4 | Release L1 and center the left stick vertically until READY.')
        say('Only UP/DOWN controls height. Sideways input, right stick and unrelated buttons are ignored.')
        say('Tap DOWN or UP, then return to vertical neutral. Wait for STEP READY each time.')
        say('At first chassis touch, stop tapping. Release L1 at rest to review.')
        say('Circle, R1, q then Enter or Ctrl+C cancels. Loss of hold cuts power.')
        termios.tcflush(fd,termios.TCIFLUSH)
        pad.begin()
        out = Output(bus,plan)
        try:
            try:
                n = operate(op,out)
            finally:
                if bus is not None:
                    bus.supply.off()
            if n is not None and bus is not None:
                # Read the retained PCA registers with motor power commanded off.
                out.confirm(n)
        finally:
            if bus is not None:
                mask = signal.pthread_sigmask(signal.SIG_BLOCK,power.pair.STOPS)
                try:
                    try:
                        bus.supply.off()
                    finally:
                        out.close()
                finally:
                    signal.pthread_sigmask(signal.SIG_SETMASK,mask)
        return n


def snapshot(data,plan):
    return {'pinout_sha256':digest(data), 'geometry':guard.layout(),
            'extrapolated':bool(plan.bench),
            'supported_fixed_hip_bench':None if not plan.bench else {
                'command_bounds_ticks':{j:list(b) for j,b in plan.bench.bounds.items()},
                'max_ankle_deg':deg(plan.path.a_max),'conditional_gap_mm':plan.bench.gap,
                'hip_heading_allowance_deg':YAW_ALLOWANCE,'oscillator_assumption_mhz':list(OSC_MHZ),
                'motion_reference_only':True},
            'profile':dict(radii_mm=list(plan.profile.radii),min_gap_mm=plan.profile.gap,
                           tracking_error_deg=list(map(deg,plan.profile.errors)),
                           verified_on_assembly=plan.profile.verified),
            'common_k_max_deg':deg(plan.path.k_max),'common_a_min_deg':deg(plan.path.a_min),
            'reference_joint_by_target':dict(plan.sources),
            'angle_deg_and_tick':{j:list(value) for j,value in plan.points.items()},
            'step12_sha256':digest({'.'.join(key):list(ch) for key,ch in plan.csv.items()})
                            if plan.csv else None}


def record(fd,plan,data,n):
    need(plan.zero and n in plan.frames and 0<n<=plan.last,'No completed lowering target.')
    say('Final settled command |',description(n,plan.path))
    say('Only save if the intended chassis underside just touched BEFORE release.')
    say('A foot snag, leg contact, a travel limit or a fall after release does not count.')
    token = 'save '+str(n)
    if cal.prompt(fd,'Type "'+token+'" to confirm observed first body contact, otherwise Enter') != token:
        say('No sitting measurement saved.')
        return
    text = cal.prompt(fd,'Measured vertical hip-axis height above foot plane at touch (mm), Enter if unmeasured')
    measured = None
    if text:
        measured = float(text)
        need(math.isfinite(measured) and measured>0,'Invalid measured height. Nothing saved.')
    k,a = angles(n,plan.path)
    obj = dict(schema='spider.sitting17.1',saved_utc=datetime.datetime.utcnow().isoformat()+'Z',
               contact='operator observed first chassis contact before power removal',
               path=plan.path.name,height_reference='hip pivot plane to foot plane',
               drop_mm=n,standing_model_mm=H0,sitting_model_mm=H0-n,
               measured_sitting_mm=measured,foot_outward_model_mm=fk2(k,a)[0]-X0,
               sitting_angles_deg={'h':0.,'k':deg(k),'a':deg(a)},
               rounded_model_hip_height_by_leg_mm=plan.projected(n),
               standing_ticks=plan.frames[0],sitting_ticks=plan.frames[n],
               calibration=snapshot(data,plan),
               use='Reference only. Recheck path, support, foot conditions and calibration before motion.')
    old = None
    if os.path.lexists(str(SIT)):
        old = read_json(SIT)
        need(isinstance(old,dict) and old.get('schema')==obj['schema'],
             'Unexpected existing result. Nothing replaced.')
        say('Previous result | drop',old['drop_mm'],'mm, path',old['path'])
        if cal.prompt(fd,'Type replace to archive and replace it')!='replace':
            say('Previous result kept.')
            return
    need(cal.read(True)==data and guard.load()==plan.profile, 'Settings changed during review. No save.')
    write_json(SIT,obj,old)
    say('SAVED',str(SIT),'|',n,'mm commanded drop | Step 16 centers unchanged.')


def show():
    result = read_json(SIT)
    need(result.get('schema')=='spider.sitting17.1','Unrecognized measurement.')
    say('Operator-confirmed contact |',result['saved_utc'],'|',result['path'])
    say('Commanded drop',result['drop_mm'],'mm | model hip height {:.3f} mm'.format(result['sitting_model_mm']))
    h = result['measured_sitting_mm']
    say('Physical hip height',str(h)+' mm' if h is not None else 'unmeasured')
    if result['calibration'].get('extrapolated'):
        say('Extrapolated bench result. Do not replay these ticks as a stand-up trajectory.')
    if result['calibration']['pinout_sha256']!=digest(cal.read(False)):
        say('WARNING | Pinout or center data changed. Recheck the reference before future use.')


def live(args,fd,plan,data):
    if plan.bench:
        need(args.extrapolate and not plan.csv,'Use explicit supported bench mode.')
        fixed_hip_clearance(plan.profile)
        plan.bench.check(plan.frames[0])
    else:
        plan.guard.require_measured()
    need(plan.zero is not None and plan.last>0,'No calibrated lowering step is available.')
    def unchanged():
        need(cal.read(True)==data and guard.load()==plan.profile and
             mappings(args,data)==(plan.points,plan.csv,plan.sources),'Calibration changed. Restart the preview.')
    unchanged()
    with ExitStack() as stack:
        bus = stack.enter_context(c.hardware())
        c.supply(stack,bus,list(c.PINS))
        c.verify(bus)
        cal.confirm_setup(fd)
        say('BOTH RAILS | Verify supply, contacts and wiring for simultaneous loaded servos.')
        say('Start with all limbs supported at the drawing zeros. Never start folded.')
        say('Keep a following support under the body and a physical power cutoff within reach.')
        say('Use a clear landing surface. Do not let electronics or leg parts bear the body.')
        if not args.planted:
            say('Each foot MUST slide freely outward and back on a level surface.')
            say('Restrain lateral body motion. Stop for any stuck foot, skew or load spike.')
        else:
            say('Use planted feet. Stop if they slip.')
        say('Watch actual first contact. This is open-loop. Release can drop the chassis.')
        say('No standing up from a folded pose. No automatic return.')
        if plan.bench:
            say('Bench only. Support the full weight throughout. Stop if any foot catches or the body tilts.')
            say('Confirm hip alignment within 10 degrees of each mount and that all widths fit the model.')
            say('Stop at the first sign of binding or unexpected motion. Contact requires visual confirmation.')
        token = 'arm bench' if plan.bench else 'arm '+plan.path.name
        need(cal.prompt(fd,'If the setup is supported and clear type "'+token+'"')==token,
             'No live run.')
        n = run_pad(args,fd,plan,bus,unchanged)
        c.verify(bus,report=False)
        say('Both relays commanded LOW. All 32 PWM channels verified FULL_OFF.')
    if n is None:
        say('No settled nonzero drop at neutral release. No file saved.')
        return
    unchanged()
    record(fd,plan,data,n)


def build(args,data):
    profile = guard.load()
    say(guard.describe(profile))
    say('Centers {}/18 | Increasing ticks decrease k and a.'.format(18-len(cal.remaining(data))))
    maps = None
    problems = []
    try:
        maps = mappings(args,data)
    except (OSError, ValueError) as exc:
        problems.append(str(exc))
    extrapolate = bool(getattr(args,'extrapolate',False))
    if not profile.verified and not extrapolate:
        problems.append('Step 15 clearance bounds are unverified. Use --profile with measured values. '
                        'For a supported fixed-hip test only, preview with --extrapolate.')
    plan = Plan(path_label(args),profile,data if maps else None,maps,extrapolate=extrapolate and bool(maps))
    say('Extrapolated bench estimates' if plan.bench else 'Shared scale interpolation' if plan.shared else
        'Calibrated interpolation' if maps else 'Angle preview only. No tick conversion.')
    plan.report()
    if plan.last==0:
        problems.append('No complete millimetre passed.')
    if problems:
        for reason in problems:
            say('LIVE BLOCKED |',reason)
        need(not args.live, 'No hardware opened. Resolve the checks above first.')
    else:
        say('Offline motion checks passed. Physical setup still needs inspection.')
    return plan


@contextmanager
def session():
    need(sys.stdin.isatty() and sys.stdout.isatty(),'Use an attended terminal.')
    fd = sys.stdin.fileno()
    need(termios.tcgetattr(fd)[3]&termios.ICANON,'Use standard terminal line input.')
    with power.pair.stop_handlers(), (c.HERE/'.center14.lock').open('a') as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise ValueError('Another robot session holds the lock. Stop it before retrying.')
        yield fd


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,allow_abbrev=False,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--live',action='store_true',help='Powered lowering after all checks')
    mode.add_argument('--practice',action='store_true',help='Bluetooth rehearsal, no GPIO or I2C')
    mode.add_argument('--enter',action='store_true',help='Enter existing readings offline, missing types only')
    mode.add_argument('--teach',nargs='*',metavar='JOINT',
                      help='LIVE one knee and one ankle. Resume missing types or name a joint.')
    mode.add_argument('--profile',action='store_true',help='Offline Step 15 assembly profile wizard')
    mode.add_argument('--show',action='store_true',help='Read the saved first-contact result')
    foot = parser.add_mutually_exclusive_group()
    foot.add_argument('--planted',action='store_true',help='Never change the standing footprint')
    foot.add_argument('--slide',action='store_true',help='Free radial foot travel, knees only')
    parser.add_argument('--csv',help='Alternative complete signed Step 12 servo CSV')
    parser.add_argument('--extrapolate',action='store_true',
                        help='Supported bench only. Estimate beyond references, keep hips centered.')
    parser.add_argument('--knee',metavar='JOINT',help='Share a specific saved knee, e.g. RM.k')
    parser.add_argument('--ankle',metavar='JOINT',help='Share a specific saved ankle, e.g. LF.a')
    parser.add_argument('--device',default='auto',help='Bluetooth event device')
    args = parser.parse_args(argv)
    if args.extrapolate and (args.teach is not None or args.enter or args.profile or args.show or args.csv):
        parser.error('--extrapolate uses travel17.json for preview, practice or live only.')
    if (args.csv or args.knee or args.ankle) and (args.teach is not None or args.enter or args.profile or args.show):
        parser.error('Choose measurement sources only for motion checks, rehearsal and lowering.')
    if args.csv and (args.knee or args.ankle):
        parser.error('Use the Step 12 CSV or shared references separately.')
    if args.slide and args.ankle:
        parser.error('--slide holds ankles at center. Omit --ankle.')
    try:
        cal.validate_modules()
        need(hasattr(cal,'pulse_count') and hasattr(cal,'InspectionPad') and cal.LAST_COUNT==4095,
             'Use the Step 16 v3 calibration file.')
        if args.show:
            show()
        elif args.profile:
            with session() as fd:
                record_profile(fd)
        elif args.enter:
            with session() as fd:
                enter(args,cal.read(True),fd)
        elif args.teach is not None:
            with session() as fd:
                teach(args,cal.read(True),fd)
        elif args.practice or args.live:
            with session() as fd:
                data = cal.read(args.live)
                plan = build(args,data)
                if args.practice:
                    say('PRACTICE | Keep servo power off. No PWM, relay or result writes.')
                    need(plan.last>0,'No feasible step.')
                    n = run_pad(args,fd,plan,None,None)
                    if n is not None:
                        say('Would offer save',n,'after contact confirmation.')
                    say('Rehearsal finished. Nothing saved.')
                else:
                    live(args,fd,plan,data)
        else:
            say('Step 17 v4 | Offline only. No controller, GPIO or I2C.')
            build(args,cal.read(False))
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        if args.live or args.teach is not None:
            print('Keep the robot supported. Verify servo power is off.',file=sys.stderr)
        print('Stopped.',str(exc) or type(exc).__name__,file=sys.stderr)
        return 1


if __name__=='__main__':
    sys.exit(main())
