"""Step 13 bench tests of the Spider Robot controller, no actuators.

Place beside imu_stream13.py on the Jetson. Use --trace FILE to diagnose a
startup CSV without opening any hardware. Use --live to test the controller
on a continuous IMU stream. Keep servo power off and the plate supported.
Add --response to --live for independent left-up and rear-up tests.
Keep level until prompted. The software resets the planned pose between tests
after a level return. The IMU estimate and its timestamps remain continuous.
Use --live --walk for a scripted forward gait on the real IMU. Add --device
auto or --device /dev/input/event2 to use the actual gamepad instead.
Run python3 pad13.py --device auto once before using a physical controller.
Neither mode writes the IMU, changes the level profile or produces PWM.
"""
import argparse
import csv
import math
import sys
import time
from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, ExitStack
from itertools import chain

from attitude11 import Raw, Observer, mean, norm, raw_units
from imu_calibrate13 import identify, load_profile, HZ, DURATION, still
from imu_check13 import opened, poll
from imu_stream13 import take, summarize, lines
from imu_tilt13 import SETTLE, ATTEMPTS, measure, save_trace
from loop12 import Controller, CENTER, RELEASED, LEGS, tilt
from rigid import angles, sub
from statics import require, number
from workspace import estimates

SPAN = 6.
MAX_DT = .04  # Same 40 ms guard as the main controller's observer.
PHASE_LIMITS = (8., 15., 15.)  # seconds to establish level, lift, return
WALK_SECONDS = 45.
TRACE_FIELDS = set('window status elapsed_s ax ay az gx gy gz accel_range_g gyro_range_dps'.split())


def load_trace(path):
    """Recompute from raw counts. Each window has its own clock."""
    windows = OrderedDict()
    with open(path, encoding='utf-8-sig', newline='') as src:
        reader = csv.DictReader(src, strict=True)
        require(TRACE_FIELDS <= set(reader.fieldnames or ()), 'Expected an imu_start13 CSV.')
        for row in reader:
            name, status = row['window'], row['status']
            require(status in ('accepted','rejected','excluded'), 'Invalid window status.')
            t = number(float(row['elapsed_s']), 'sample time')
            seq = windows.setdefault((name, status), [])
            require(t >= 0 and (not seq or t > seq[-1].t), 'Bad timestamps in ' + name)
            s = Raw(t, tuple(int(row[k]) for k in ('ax','ay','az')),
                    tuple(int(row[k]) for k in ('gx','gy','gz')),
                    int(row['accel_range_g']), int(row['gyro_range_dps']))
            raw_units(s)
            seq.append(s)
    require(any(k[1] != 'excluded' for k in windows), 'No measured windows in the trace.')
    return windows


def analyze(path):
    print('Saved trace   ' + path)
    total = clean = 0
    for (name, status), seq in load_trace(path).items():
        if status == 'excluded':
            continue
        total += 1
        stats = measure(seq)
        a = [raw_units(s)[0] for s in seq]
        center = mean(a)
        da = [norm(sub(v, center)) for v in a]
        ia = max(range(len(da)), key=da.__getitem__)
        ig = stats['at']
        try:
            still(seq)
            outcome = 'accepted'
            clean += 1
        except ValueError as exc:
            outcome = 'rejected'
            why = str(exc)
        print('{} {} | peak accel deviation {:.4f} g | peak gyro deviation {:.3f} deg/s'.format(
            name, outcome, da[ia], math.degrees(stats['peak'])))
        if outcome != status:
            print('  Saved status was {}. Recheck the source file.'.format(status))
        if outcome == 'rejected':
            print('  ' + why)
            print('  Peak times in window   accel {:.3f} s   gyro {:.3f} s   separation {:.1f} ms'.format(
                seq[ia].t, seq[ig].t, 1000*abs(seq[ia].t-seq[ig].t)))
            print('  At gyro peak   accel deviation {:.4f} g   |a| {:.4f} g'.format(da[ig], norm(a[ig])))
            print('  Hits   accel >=0.10 g {}/{}   gyro >=2 deg/s {}/{}'.format(
                sum(x >= .10 for x in da),len(seq),stats['hits'],len(seq)))
            print('  Time s    accel deviation g    gyro deviation deg/s')
            selected = sorted({i for j in (ia,ig) for i in range(max(0,j-2),min(len(seq),j+3))})
            for i in selected:
                print('  {:6.3f}          {:7.4f}                {:7.3f}'.format(
                    seq[i].t, da[i], math.degrees(norm(stats['residuals'][i]))))
    print('Trace recheck   {}/{} windows accepted. No recorded data changed.'.format(clean,total))


class Timing:
    """One bus reader. Keep all terminal I/O out of the sampling loop."""
    def __init__(self, bus):
        self.bus = bus
        self.phase = 'settling'
        self.max_gap = 0.
        self.read_at = self.read_ms = self.last_read_ms = 0.
        self.checks = []
        self.frames = []
        self.snapshots = []
        self.roll = self.pitch = self.joint = 0.
        self.peak_target = None
        self.trials = ()
        self.walk = None

    def read_i2c_block_data(self, address, reg, length):
        # poll() still timestamps each transfer at its midpoint.
        self.last_read_ms = self.read_ms
        self.read_at = time.monotonic()
        data = self.bus.read_i2c_block_data(address, reg, length)
        self.read_ms = 1000.*(time.monotonic() - self.read_at)
        return data

    def report(self):
        for record, why, duration, count in self.checks:
            lines(record, why)
            print('  Startup analysis {:.2f} ms | IMU samples during handoff {}'.format(
                duration, count))
        print('Maximum IMU interval across all phases {:.3f} ms'.format(self.max_gap))
        if not self.frames:
            print('No active frames completed.')
            return
        for t, r, p, left, right in self.snapshots:
            print('{:4.1f}s  roll {:+.3f}  pitch {:+.3f}  LM knee {:+.3f}  RM knee {:+.3f} deg'.format(
                t, r, p, left, right))
        gap, read, obs, ctrl, total = zip(*self.frames)
        print('{} timing | {} frames | first gap {:.3f} ms | max gap {:.3f} ms'.format(
            'GAIT' if self.walk else 'STAND', len(gap), gap[0], max(gap)))
        print('Peak times in ms | I2C {:.2f} | observer {:.2f} | controller {:.2f}'.format(
            max(read), max(obs), max(ctrl)))
        slow = sum(x >= 1000./HZ for x in total)
        print('Read start to validated frame | mean {:.2f} ms | max {:.2f} ms | >=20 ms {}/{}'.format(
            sum(total)/len(total), max(total), slow, len(total)))
        worst = max(range(len(total)), key=total.__getitem__)
        print('Slowest frame {} | I2C {:.2f} ms | observer {:.2f} ms | controller {:.2f} ms'.format(
            worst+1, read[worst], obs[worst], ctrl[worst]))
        if self.peak_target:
            i, key, q, roll, pitch = self.peak_target
            print('Peak target at frame {} | {}.{} {:+.3f} deg | planned roll {:+.3f}, pitch {:+.3f} deg'.format(
                i, key[0], key[1], q, roll, pitch))
        if slow:
            print('Timing review needed. At least one frame used the full 20 ms budget.')
        if self.walk:
            self.walk.report(total, worst)
        for trial in self.trials:
            trial.report()


def guard_clock(stream, timing=None):
    """Check every interval, including retries and both sides of startup."""
    last = None
    work_ms = 0.
    for sample in stream:
        if last is not None:
            dt = sample.t - last
            if timing is not None:
                timing.max_gap = max(timing.max_gap, 1000.*dt)
            if not (0. < dt <= MAX_DT + 1.e-10):
                msg = 'IMU interval {:.3f} ms outside (0, 40] ms.'.format(1000.*dt)
                if timing is not None:
                    msg += (' Phase {} after {} {} frames. Previous loop work {:.2f} ms,'
                            ' previous/current I2C {:.2f}/{:.2f} ms.').format(
                                timing.phase, len(timing.frames), 'gait' if timing.walk else 'STAND', work_ms,
                                timing.last_read_ms, timing.read_ms)
                raise ValueError(msg)
        last = sample.t
        before = time.monotonic()
        yield sample
        work_ms = 1000.*(time.monotonic() - before)


def check_window(rows, label):
    """Worker gets a completed window only. No device or controller access."""
    stamp = time.monotonic()
    record = []
    cal, why = summarize(rows, label, record)
    return cal, why, record[0], 1000.*(time.monotonic() - stamp)


class Response:
    """Score signed changes over a short interval, independent of prior offsets.

    The cue thresholds select data for this diagnostic only. The Step 12
    feedback law, travel checks, rate cap and tilt limits are unchanged.
    """
    def __init__(self, axis, ctrl):
        self.axis = axis
        self.ctrl = ctrl
        self.name = ('roll', 'pitch')[axis]
        self.edge = ('LEFT side', 'REAR edge (nose down)')[axis]
        self.legs = (('LM', 'RM'), ('LF', 'RF', 'LR', 'RR'))[axis]
        self.signs = ((1, -1), (-1, -1, 1, 1))[axis]
        self.phase = 0
        self.since = 0.
        self.quiet = None
        self.reference = None
        self.rates = []
        self.peak = 0.
        self.result = None
        self.returned = None

    def update(self, t, fix, frame, previous):
        if t-self.since >= PHASE_LIMITS[self.phase]:
            issue = ('Could not confirm level', 'No clear positive '+self.name+' interval',
                     'Could not confirm the return to level')[self.phase]
            raise ValueError(issue+'. Return the plate to its level support.')
        if self.phase != 1:
            # Require a settled, level return before starting a new plan.
            if math.degrees(tilt(fix.R)) > .4 or math.degrees(norm(fix.omega)) >= 2.:
                self.quiet = None
            elif self.quiet is None:
                self.quiet = t
            elif t-self.quiet >= 1.:
                if self.phase == 2:
                    self.returned = math.degrees(tilt(fix.R))
                    return True
                self.since, self.phase, self.quiet = t, 1, None
                print('LIFT   Gently raise the {} a few degrees. Hold until LEVEL.'.format(
                    self.edge), flush=True)
            return False

        primary, other = frame.measured[self.axis], frame.measured[1-self.axis]
        self.peak = max(self.peak, math.degrees(primary))
        # A short interval of predominantly single-axis tilt rejects one-sample
        # spikes. A fixed, measured angle or a phone is unnecessary.
        if primary < math.radians(1.) or abs(other) > .5*primary:
            self.reference = None
            self.rates.clear()
            return False
        if self.reference is None:
            self.reference = frame
            self.limited = False
            return False
        self.rates.append(frame.correction[self.axis])
        self.limited |= max(tilt(previous.pose.R), tilt(frame.pose.R)) >= self.ctrl.cfg.tilt_limit-1.e-8
        dt = t-self.reference.t
        if dt < .20-1.e-9:
            return False
        delta = [math.degrees(frame.q[leg,'k']-self.reference.q[leg,'k']) for leg in self.legs]
        plan = math.degrees(angles(frame.pose.R)[self.axis]-angles(self.reference.pose.R)[self.axis])
        correct = (max(self.rates) < 0. and plan < 0. and
                   all(s*d > 0. for s, d in zip(self.signs, delta)))
        status = 'INCONCLUSIVE (plan at limit)' if self.limited else ('PASS' if correct else 'CHECK SIGNS')
        self.result = (status, math.degrees(primary), math.degrees(sum(self.rates)/len(self.rates)),
                       dt, plan, delta)
        self.since, self.phase = t, 2
        print('LEVEL   Return gently to the original support and keep still.', flush=True)
        return False

    def report(self):
        if self.result is None:
            if self.phase == 1:
                print('{} test incomplete | peak positive tilt {:.2f} deg'.format(self.name, self.peak))
            return
        status, measured, rate, dt, plan, delta = self.result
        print('{} direction {} | measured {:+.2f} deg | mean correction {:+.2f} deg/s'.format(
            self.name.upper(), status, measured, rate))
        knees = '  '.join('{} {:+.3f}'.format(l, d) for l, d in zip(self.legs, delta))
        print('  Changes in {:.3f} s | planned {} {:+.3f} deg | knees (deg) {}'.format(
            dt, self.name, plan, knees))
        if self.returned is not None:
            print('  Returned to level | measured tilt {:.3f} deg'.format(self.returned))
        else:
            print('  Return to level unconfirmed.')


def gamepad(stack, path):
    """Load only the verified controller profile, before attempting to open I2C."""
    from pad13 import discover, describe
    from jetson12 import USBPad
    node, dev, ec = discover(stack, path)
    pad = USBPad(dev, ec, 'ABS_RX', 'ABS_RY')
    require(pad.profile is not None, 'Run python3 pad13.py --device auto first.')
    print('Gamepad', node, dev.name, '| ps5_map13.json')
    describe(pad.profile)
    return pad


class Walk:
    """One preview of the installed ripple gait. Only the live Pad can arm real-input mode."""
    def __init__(self, pad):
        self.pad = pad
        self.pad_ms = 0.
        self.request = None
        self.ready = False
        self.wait_status = False
        self.center_at = self.release_at = None
        self.stopped = False
        self.states = []
        self.groups = []
        self.rise = dict.fromkeys(LEGS, 0.)
        self.costs = []
        self.margin = self.sigma = float('inf')
        self.forward = 0.

    def read(self, stream):
        # Drain events even during stationary startup. Never synthesize a
        # release, a hold or a movement if a physical gamepad was selected.
        for s in stream:
            if self.pad is not None:
                start = time.monotonic()
                self.request = self.pad.get()
                self.pad_ms = 1000.*(time.monotonic()-start)
                require(not self.request.stop, 'Circle stop requested.')
            yield s

    def command(self, t):
        require(t < WALK_SECONDS, 'Gait preview timed out. Release L1 and center the sticks.')
        if self.pad is not None:
            return self.request
        if t < .5 or (self.release_at is not None and t >= self.release_at+.3):
            return RELEASED
        if t < 1.5 or (self.center_at is not None and t >= self.center_at+.5):
            return CENTER
        return CENTER._replace(ly=-.55)

    def step(self, t, ctrl, R):
        request = self.command(t)
        try:
            frame = ctrl.step(t, request, R)
        except ValueError as exc:
            # A completed test must end through the real Step 12 stop path.
            if (self.release_at is not None and not request.hold and
                    ctrl.state == 'STOP' and str(exc) == 'L1 released'):
                self.stopped = True
                return None
            raise
        if frame is None and self.pad is not None:
            if ctrl.released and not self.ready:
                print('READY   With sticks centered, hold L1. Keep holding it until RELEASE.', flush=True)
            elif self.ready and not ctrl.released:
                print('Reset input. Release L1 and center both sticks.', flush=True)
            if t >= 2. and not ctrl.released and not self.wait_status:
                print('Waiting for neutral | sticks LX LY RX RY {} | L1 {} R1 {}'.format(
                    tuple(round(v, 3) for v in request[:4]), request.hold, request.pose), flush=True)
                self.wait_status = True
            self.ready = ctrl.released
        return frame

    def record(self, frame, ctrl):
        self.costs.append((frame.state, self.pad_ms))
        if not self.states:
            require(frame.state == 'STAND', 'Expected STAND before the first step.')
            if self.pad is not None:
                print('FORWARD   Push the left stick halfway up and hold until CENTER.', flush=True)
        if not self.states or frame.state != self.states[-1]:
            self.states.append(frame.state)
        self.sigma = min(self.sigma, frame.sigma)
        self.margin = min(self.margin, frame.margin)
        self.forward = frame.pose.p[0]
        for leg in ctrl.contacts.air:
            self.rise[leg] = max(self.rise[leg], frame.feet[leg].p[2]-ctrl.home[leg][2])
        if self.pad is not None:
            p = self.request
            require(not p.pose and max(abs(p.rx), abs(p.ry)) <= ctrl.cfg.dead,
                    'Keep R1 released and the right stick centered. Check the right axis mapping.')
            if math.hypot(p.lx, p.ly) > ctrl.cfg.dead:
                require(-p.ly > abs(p.lx), 'Use the left stick forward for this test.')
        if self.release_at is not None:
            require(frame.state == 'STAND', 'New motion after landing. Repeat the preview.')
        if ctrl.lifts > len(self.groups):
            groups = ctrl.timing.groups
            expected = groups[len(self.groups) % len(groups)]
            require(set(LEGS)-set(frame.stance) == set(expected), 'Unexpected swing pair.')
            self.groups.append('+'.join(expected))
            if len(self.groups) == len(groups):
                self.center_at = frame.t
                if self.pad is not None:
                    print('CENTER   Center the left stick now. Continue holding L1.', flush=True)
        if (self.center_at is not None and self.release_at is None and
                frame.state == 'STAND' and set(frame.stance) == set(LEGS)):
            require(self.forward > 0., 'The plan did not advance along +X.')
            require(min(self.rise.values()) > 0. and all(
                abs(frame.feet[l].p[2]-ctrl.home[l][2]) < 1.e-6 for l in LEGS),
                'At least one planned foot did not lift and return to its original height.')
            self.release_at = frame.t
            if self.pad is not None:
                print('RELEASE   All six feet are down in the plan. Release L1 now.', flush=True)

    def report(self, totals, worst):
        if not self.costs:
            return
        print('States', ' -> '.join(self.states))
        print('Planned swing pairs', '  '.join(self.groups) or 'none')
        print('Peak planned foot lift (mm)', '  '.join(
            '{} {:.2f}'.format(l, self.rise[l]) for l in LEGS))
        print('Planned X {:+.2f} mm | min support margin {:.2f} mm | min sigma {:.2f} mm/rad'.format(
            self.forward, self.margin, self.sigma))
        if len(self.costs) == len(totals):
            phase, ms = self.costs[worst]
            print('Slowest frame state {} | gamepad {:.2f} ms | overall p99 {:.2f} ms'.format(
                phase, ms, sorted(totals)[math.ceil(.99*len(totals))-1]))
            for state in ('STAND','WALK','LAND'):
                part = [x for (key,_), x in zip(self.costs, totals) if key == state]
                if part:
                    print('  {} | mean {:.2f} ms | max {:.2f} ms | >=20 ms {}/{}'.format(
                        state, sum(part)/len(part), max(part), sum(v >= 1000./HZ for v in part), len(part)))


def preview(stream, obs, ctrl, timing, trial=None):
    # Only fresh reads enter the controller. The observer's clock never resets.
    origin = obs.t
    walk = timing.walk
    if walk is None:
        ctrl.step(0., RELEASED, obs.fix.R)
    report_at = 0.
    previous = None
    for s in stream:
        start = time.monotonic()
        gap = s.t - obs.t
        t = s.t - origin
        fix = obs.step(s)
        middle = time.monotonic()
        frame = walk.step(t, ctrl, fix.R) if walk else ctrl.step(t, CENTER, fix.R)
        end = time.monotonic()
        if walk and frame is None:
            if walk.stopped:
                return
            continue
        states = ('STAND', 'WALK', 'LAND') if walk else ('STAND',)
        require(frame is not None and frame.state in states and len(frame.q) == 18
                and not frame.pulses, 'Unexpected controller state or PWM data. Stopping.')
        require(all(math.isfinite(q) for q in frame.q.values()), 'Invalid joint angle.')
        total = time.monotonic() - timing.read_at
        timing.frames.append((1000.*gap, timing.read_ms, 1000.*(middle-start),
                              1000.*(end-middle), 1000.*total))
        roll, pitch = map(math.degrees, frame.measured[:2])
        timing.roll = max(timing.roll, abs(roll))
        timing.pitch = max(timing.pitch, abs(pitch))
        peak = math.degrees(max(map(abs, frame.q.values())))
        if peak > timing.joint or timing.peak_target is None:
            timing.joint = peak
            key = max(frame.q, key=lambda k: abs(frame.q[k]))
            timing.peak_target = (len(timing.frames), key, math.degrees(frame.q[key]),
                                  *map(math.degrees, angles(frame.pose.R)[:2]))
        if walk:
            timing.phase = frame.state
            walk.record(frame, ctrl)
            continue
        if trial is not None:
            if trial.update(t, fix, frame, previous):
                return
            previous = frame
            continue
        if t >= report_at:
            timing.snapshots.append((t, roll, pitch, math.degrees(frame.q['LM','k']),
                                     math.degrees(frame.q['RM','k'])))
            report_at += 1.
        if t >= SPAN:
            return
    raise ValueError('The preview ended early.')


def acquire(stream, worker, ctrl, R, timing, history):
    warm = take(stream, SETTLE)
    warm_stats = worker.submit(measure, warm)
    for k in range(1, ATTEMPTS + 1):
        label = 'Trial {}/{}'.format(k, ATTEMPTS)
        timing.phase = label
        rows = take(stream, DURATION)
        timing.phase = label + ' analysis'
        job = worker.submit(check_window, rows, label)
        pending = []
        # The main thread keeps reading while the worker runs the original
        # stillness checks. No sleeps or fixed delay replace a real sample.
        while not job.done():
            sample = next(stream, None)
            require(sample is not None, 'IMU stream ended during startup analysis.')
            pending.append(sample)
        # A single worker finishes the warm-up checks before this job.
        if k == 1:
            history.append(('settle', 'excluded', warm, warm_stats.result()))
        cal, why, record, elapsed = job.result()
        history.append(record)
        timing.checks.append((record, why, elapsed, len(pending)))
        if cal is None:
            # The next candidate starts immediately after the failed one.
            stream = chain(pending, stream)
            continue
        timing.phase = 'observer initialization'
        require(cal.start == rows[-1].t, 'Calibration time differs from the last sample.')
        obs = Observer(cal, R_BI=R, max_dt=MAX_DT)
        require(tilt(obs.fix.R) <= math.radians(2.), 'Start with body close to level')
        # Preserve the time and order of every read since calibration.
        # None of these buffered samples is issued as a control frame.
        for s in pending:
            require(tilt(obs.step(s).R) <= math.radians(2.), 'Start with body close to level')
        if timing.trials:
            for trial in timing.trials:
                timing.phase = 'STAND '+trial.name
                # Fresh simulated plan per axis, one uninterrupted IMU stream.
                preview(stream, obs, trial.ctrl, timing, trial)
        else:
            timing.phase = 'WAIT' if timing.walk else 'STAND'
            preview(stream, obs, ctrl, timing)
        return
    raise ValueError('No valid stationary window. Controller preview stayed off.')


def run(bus, args, history, pad=None):
    device = identify(bus, args)
    R = load_profile(args.profile, device)
    print('Step 13 v5 | IMU read only. Keep servo power disconnected. Start level and still.')
    print('No PWM. Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
    ctrl = Controller(limits=estimates())
    from leg_guard15 import describe
    print(describe(ctrl.check.guard.data))
    timing = Timing(bus)
    span = SPAN
    if args.walk:
        require((pad is not None) == (args.device is not None), 'Missing or unexpected input device.')
        timing.walk = Walk(pad)
        span = WALK_SECONDS
        print('Keep the plate level throughout. Only the software model walks.')
        if pad is None:
            print('Scripted ripple gait with virtual sticks on live IMU data.', flush=True)
        else:
            print('Release L1 and R1. Center both sticks and wait for READY. Circle or Ctrl+C stops.', flush=True)
    elif args.response:
        timing.trials = (Response(0, ctrl), Response(1, Controller(limits=estimates())))
        span = len(timing.trials)*sum(PHASE_LIMITS)
        print('Wait for LIFT. Test 1 left side up, test 2 rear up. Return on LEVEL.')
        print('Aim for a small tilt (about 2-3 deg). Stop with Ctrl+C at any time.', flush=True)
    else:
        print('Checking startup, then 6 s of STAND. Results print at the end. Allow up to 20 s.', flush=True)
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            worker.submit(time.monotonic).result()  # start thread before the first read
            with opened(bus, args.address, HZ, wake=False) as (ar, gr):
                require(identify(bus, args) == device, 'IMU configuration changed before startup.')
                duration = SETTLE + ATTEMPTS*(DURATION+.25) + span + 1.
                stream = guard_clock(poll(timing, args.address, ar, gr, HZ, duration), timing)
                if timing.walk:
                    stream = timing.walk.read(stream)
                acquire(stream, worker, ctrl, R, timing, history)
        require(identify(bus, args) == device, 'IMU setup changed. Disregard the run.')
    finally:
        timing.report()
        if timing.trials:
            for trial in timing.trials:
                print(trial.ctrl.check.guard.report())
        else:
            print(ctrl.check.guard.report())
        sys.stdout.flush()
    print('Peak absolute roll {:.3f} deg | pitch {:.3f} deg | joint request {:.3f} deg'.format(
        timing.roll, timing.pitch, timing.joint))
    require(all(t.returned is not None and t.result and t.result[0] == 'PASS' for t in timing.trials),
            'Direction test needs review. No PWM was generated.')
    if timing.walk:
        require(timing.walk.stopped and ctrl.state == 'STOP', 'Gait stop was not confirmed.')
        label = 'Gamepad' if pad is not None else 'Scripted'
        print('{} gait sequence PASS | L1 release stopped the preview | {} frames, no PWM'.format(
            label, len(timing.frames)))
    else:
        print('STAND complete   {} frames, 18 joint targets per frame, no PWM'.format(len(timing.frames)))


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False,
                              formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--trace',metavar='CSV',help='Inspect a prior imu_start13 trace offline')
    p.add_argument('--live',action='store_true',help='Run Step 12 with IMU reads, stationary by default')
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--response',action='store_true',help='With --live, follow two guided tilts')
    mode.add_argument('--walk',action='store_true',help='With --live, preview a ripple gait on a stationary plate')
    p.add_argument('--device',help='With --walk, use a DualSense. Supply auto or the event path')
    p.add_argument('--right-axes',nargs=2,help=argparse.SUPPRESS)
    p.add_argument('--bus',type=int,default=1)
    p.add_argument('--address',type=lambda x:int(x,0),choices=[0x68,0x69],default=0x68)
    p.add_argument('--profile',default='imu_level13.json')
    args=p.parse_args(argv)
    if (args.response or args.walk) and not args.live:
        p.error('Use --live for the guided bench tests.')
    if args.device is not None and (not args.walk or not args.device.strip()):
        p.error('--device needs --live --walk and a gamepad path or auto.')
    if args.right_axes:
        p.error('Stick and button mappings now come from python3 pad13.py --device auto.')
    if not (args.trace or args.live):
        p.error('Select --trace FILE, --live, or both.')
    history=[]
    try:
        if args.trace:
            analyze(args.trace)
        if args.live:
            require(args.bus >= 0,'Check the bus number.')
            try:
                from smbus2 import SMBus
            except ImportError:
                from smbus import SMBus
            with ExitStack() as stack:
                pad=None
                if args.device is not None:
                    pad=gamepad(stack, args.device)
                bus=stack.enter_context(closing(SMBus(args.bus)))
                run(bus,args,history,pad)
    except KeyboardInterrupt:
        print('Stopped.')
        return 130
    except (ImportError,ValueError,TypeError,KeyError,ArithmeticError,OSError,IndexError,RuntimeError,AttributeError,csv.Error) as exc:
        print('Stopped. {}'.format(exc),file=sys.stderr)
        return 1
    finally:
        if any(group[1]=='rejected' for group in history):
            try:
                print('Saved new startup trace',save_trace(history))
            except OSError as exc:
                print('Could not save trace. {}'.format(exc),file=sys.stderr)
    return 0


if __name__=='__main__':
    raise SystemExit(main())
