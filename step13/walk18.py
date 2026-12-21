#!/usr/bin/env python3
"""Spider Robot / Step 18 v3. Body and field-oriented walking on level ground. Python 3.6+.

Run alongside sit17.py v4 and the installed Step 13-16 modules.
  python3 walk18.py --hip-check --live   measure RM.h only, with legs unloaded
  python3 walk18.py                      compare light, half and full stick offline
  python3 walk18.py --practice           simulated yaw, Bluetooth only
  python3 walk18.py --practice --imu     real yaw and Bluetooth, no PWM or GPIO
  python3 walk18.py --live               estimate gyro bias, stand, then walk
  python3 walk18.py --live --once        one cycle per stick excursion
  python3 walk18.py --live --body-only   previous walking mode without IMU

Keep still while the gyro starts. With --live, standing starts automatically
on neutral after startup. Keep clear before launching. Start belly down with
hips aligned and the legs in the tested sitting pose. Use a support that can
catch the body and a physical power cutoff. R1, q then Enter, Ctrl+C or
controller loss cuts power and can drop the robot. No automatic rearming.

Left stick moves. Right horizontal turns. Start in BODY, relative to the nose.
Tap L1 to toggle FIELD, relative to the nose direction at READY. Tap again
for BODY. A change waits for touchdown, or cycle end during --once. Type
zero and press Enter while standing still to set the current nose direction
as field forward. The IMU measures relative rotation and heading can drift.
It runs in both modes so switching modes preserves the reference.
Circle selects Wave -> Ripple -> Tripod -> Wave after touchdown.
Each X tap raises the requested top walking and turning rates by 5% for all
gaits, starting with the next group. The setting resets on program restart.
The servo update loop and the light-stick speed stay the same. Joint rate
limits and Jetson timing can reduce the achieved speed.
Center the drive axes to land and stand. At 25% travel you get the old
full-stick pace. A deeper push increases stride AND step frequency. In --once
the first 0.20 s of a stick push selects one complete cycle at the strongest
requested speed. FIELD single cycles fix the reference at launch and use
the planned turn for that one cycle. Recenter before repeating. Right Y is ignored.
If a matching Step 17 record is loaded, typing sit then Enter at rest requests
the saved descent after stepping home. Only use on the tested surface.
Heading only. No automatic body leveling or contact estimation.
"""
import argparse
import math
import os
import select
import signal
import sys
import time
from collections import namedtuple
from contextlib import ExitStack, contextmanager
from pathlib import Path
from types import SimpleNamespace

try:
    import sit17 as sit
    from sit17 import cal, c, power, guard, need, say, rad, deg
    from leg_frames import LEGS, home_targets, solve_body_targets
    from spider_math_hip import G, MOUNTS, ZERO, body_fk, rz, sub, smooth, swing
    from direction import advance, anchor, sticks, in_body
    from gait import schedule
    from statics import support
    import workspace
except ImportError as exc:
    sys.exit('Install in ~/spider_robot/step13 with Step 17 v4. '+str(exc))

GAITS = ('wave','ripple','tripod')
HOME = home_targets()
RADIUS = max(math.hypot(x,y) for x,y,z in HOME.values())
HIP = Path(__file__).resolve().with_name('hip18.json')
LEVEL = HIP.with_name('imu_level13.json')
IMU_ADDR = 0x68
TEST_JOINT = 'RM.h'
SAMPLE = 12
DEAD = .14                  # keep the previously tested neutral zone
LIGHT = .25                 # old full speed at this much raw stick travel
DT = .025                   # 40 control updates/s. PCA frequency stays unchanged.
SLOT = 40                   # frames per group at light input and when parking
FAST = {'wave':18, 'ripple':18, 'tripod':20}   # shortest group including landing
LIFT = 12.                  # mm
SLOW_STRIDE, SLOW_TURN = 18., rad(4.)
STRIDE, TURN = 54., rad(12.)                  # pure motion per complete cycle
MAX_JOINT_STEP = 3.         # degrees per frame, same as the existing PWM writer
TAP = 1.05
# Allow for an unloaded, straight-up lift to the apex and back with
# one contact sample. The actual IK may require more samples in a swing.
APEX = sit.ik2(sit.X0,-sit.H0+LIFT)
MIN_SLOT = 1+2*math.ceil(max(abs(deg(v)) for v in APEX)/MAX_JOINT_STEP)
MAX_TAPS = math.floor(math.log(min(FAST.values())/MIN_SLOT)/math.log(TAP))
CAPTURE = .20               # single-cycle mode only
FRAME = namedtuple('Frame','counts margin gap q actual')
Input = namedtuple('Input','command circles boosts line toggles')
START = 'python3 walk18.py --hip-check --live'


class Stop(Exception):
    """Operator requested an immediate cut."""


def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))


class HeadingIMU:
    """One 14-byte burst per control tick on the same bus as the PCA boards."""
    def __init__(self,stack,bus,wake):
        import imu_check13 as imu
        import attitude11 as attitude
        from rigid import I, angles
        self.bus,self.imu,self.attitude,self.angles=bus,imu,attitude,angles
        self.ranges=stack.enter_context(imu.opened(bus,IMU_ADDR,1./DT,wake=wake))
        conf=imu.configuration(bus,IMU_ADDR,1./DT)
        self.checks=tuple(zip((imu.WHO,imu.PWR,0x6c,0x1c,0x1b,0x1a,0x19),conf))
        self.mount=I
        if LEVEL.is_file():
            from imu_calibrate13 import load_profile
            device=dict(bus=1,address=IMU_ADDR,who_am_i=conf[0],accel_config=conf[3],
                        gyro_config=conf[4],config=conf[5],sample_div=conf[6])
            self.mount=load_profile(LEVEL,device)
        say('IMU | bus 1, 0x68, ID {:#04x} |'.format(conf[0]),
            'Step 13 level reference' if LEVEL.is_file() else 'No trim file. Assuming axes aligned.')
        self.count=0
        self.previous=None
        self.first=True

    def read(self):
        # Spread configuration checks over the loop. No concurrent I2C worker.
        if self.count%4==0:
            reg,expected=self.checks[(self.count//4)%len(self.checks)]
            need(self.imu.read_reg(self.bus,IMU_ADDR,reg)==expected,
                 'IMU register {:#04x} changed.'.format(reg))
        self.count+=1
        start=time.monotonic()
        block=self.bus.read_i2c_block_data(IMU_ADDR,self.imu.DATA,14)
        end=time.monotonic()
        need(0.<=end-start<.1,'Slow IMU burst.')
        row=self.imu.unpack14(block,(start+end)*.5,*self.ranges)
        sample=row.accel,row.gyro
        need(any(row.accel) and set(row.accel+row.gyro)!={-1},'Invalid IMU data.')
        if sample!=self.previous:
            self.changed=row.t
            self.previous=sample
        need(row.t-self.changed<.30,'IMU stream appears frozen.')
        return row

    def calibrate(self,poll):
        say('IMU | Keep still for about 2.5 s. Estimating gyro bias before standing.')
        # Discard settling readings. Keep sampling between retries, including
        # the gamepad, so its stop latch and Bluetooth reports stay current.
        since=time.monotonic()
        rows=[]
        tries=0
        while True:
            start=time.monotonic()
            poll()
            row=self.read()
            if row.t-since>=.45:
                rows.append(row)
            if rows and row.t-rows[0].t>=2.:
                try:
                    need(len(rows)>=40,'Too few IMU samples.')
                    need(len({x.gyro for x in rows})>1,'Gyroscope appears frozen.')
                    estimate=self.attitude.calibrate(rows,rows[-1].t-rows[0].t)
                except power.pair.Stop:
                    raise
                except ValueError as exc:
                    tries+=1
                    if tries>=3:
                        raise
                    say('IMU |',exc,'Retrying while still.')
                    rows=[]
                    since=time.monotonic()
                else:
                    self.obs=self.attitude.Observer(estimate,R_BI=self.mount,max_dt=.10)
                    say('IMU | Bias XYZ {:+.3f} {:+.3f} {:+.3f} deg/s.'.format(
                        *(deg(x) for x in estimate.bias)))
                    return
            time.sleep(max(0.,DT-(time.monotonic()-start)))

    def yaw(self):
        # No integration across the pause between calibration and standing.
        # Reset the clock once, before READY, and never conceal later gaps.
        if self.first:
            self.previous=None
        sample=self.read()
        if self.first:
            self.attitude.raw_units(sample)
            self.obs.t=sample.t
            self.first=False
            return 0.
        return self.angles(self.obs.step(sample).R)[2]


class Orientation:
    """Tap L1 to change translation axes. The reference survives mode changes."""
    def __init__(self,sensor=None,simulated=False,report=say):
        self.sensor,self.simulated,self.say=sensor,simulated,report
        self.source='IMU' if sensor else 'SIM' if simulated else 'OFF'
        self.available=bool(sensor or simulated)
        self.field=self.selected=self.hold=False
        self.yaw=self.reference=0.
        self.next_report=0.

    @property
    def relative(self):
        return wrap(self.yaw-self.reference)

    @property
    def heading(self):
        return self.relative if self.field else None

    def track(self,walker):
        if not self.available:
            return
        try:
            self.yaw=self.sensor.yaw() if self.sensor else walker.planned_yaw
            need(math.isfinite(self.yaw),'Invalid heading.')
        except power.pair.Stop:
            raise
        except (OSError,ValueError,ArithmeticError,TypeError,RuntimeError) as exc:
            self.available=False
            self.hold=self.field or self.selected
            self.selected=self.field=False
            self.say('IMU | Heading unavailable until restart.',exc)
            if self.hold:
                # Cancel any captured cycle. Finish only the swing already
                # airborne. Never reinterpret a held field stick as BODY.
                walker.batch=None
                walker.wait_neutral=False
                self.say('LAND | Hold after touchdown. Center sticks and tap L1 for BODY.')
            else:
                self.say('BODY remains active. L1 field drive unavailable.')

    def request(self,taps,walker,centered):
        if taps%2==0:
            return
        if self.hold:
            if centered and not walker.active:
                self.hold=False
                self.say('L1 | BODY resumed. Restart to recover the IMU.')
            else:
                self.say('L1 | Center both sticks and wait for touchdown before resuming BODY.')
        elif not self.available:
            self.say('L1 | No heading. BODY only.')
        else:
            self.selected=not self.selected
            if walker.active or walker.batch is not None:
                self.say('L1 | queued', 'FIELD' if self.selected else 'BODY',
                         'at cycle end.' if walker.once else 'at touchdown.')

    def apply(self,walker):
        if self.field!=self.selected and not walker.active and walker.batch is None:
            self.field=self.selected
            self.say('L1 |', 'FIELD' if self.field else 'BODY',
                     '| {} heading {:+.1f} deg'.format(self.source,deg(self.relative)))

    def zero(self,walker,centered):
        if not self.available:
            self.say('No heading to reset.')
        elif not centered or walker.active or walker.batch is not None:
            self.say('Center both sticks and wait for STAND, then type zero again.')
        else:
            self.reference=self.yaw
            self.say('ZERO | Current nose is field forward. Heading 0 deg.')

    def status(self,now,cmd):
        if now<self.next_report or not self.available:
            return
        self.next_report=now+.5
        body=in_body(cmd,'world',self.relative) if self.field else cmd
        self.say('{} {} | yaw {:+6.1f} deg | stick in body axes, mm/cycle | '
                 'forward {:+5.1f}  left {:+5.1f} | turn {:+5.1f} deg/cycle'.format(
                     self.source,'FIELD' if self.field else 'BODY',
                     deg(self.relative),body[0],body[1],deg(body[2])))


def command(lx,ly,rx):
    """Translation in the selected axes and yaw in radians per cycle."""
    x,y,w=sticks(lx,ly,rx,1.,1.,DEAD)
    linear=math.hypot(x,y)
    power_in=max(linear,abs(w))
    if not power_in:
        return ZERO
    # sticks() has removed the dead zone and normalized the remaining travel.
    light=(LIGHT-DEAD)/(1.-DEAD)
    if power_in<=light:
        amount=power_in/light
        length,angle=SLOW_STRIDE*amount,SLOW_TURN*amount
    else:
        amount=min(1.,(power_in-light)/(1.-light))
        length=SLOW_STRIDE+(STRIDE-SLOW_STRIDE)*amount
        angle=SLOW_TURN+(TURN-SLOW_TURN)*amount
    # Mix in normalized units. A full combo cannot use two full strides.
    # The sum of translation and turning travel at radius RADIUS is <= length.
    mix=linear+abs(w)
    return length*x/mix,length*y/mix,angle*w/mix


def effort(cmd):
    return min(1.,math.hypot(cmd[0],cmd[1])/STRIDE+abs(cmd[2])/TURN)


def period_frames(gait,cmd,taps=0):
    """Increase cadence above LIGHT. Count complete swings and contact gaps."""
    baseline=SLOW_STRIDE/STRIDE
    push=max(0.,(effort(cmd)-baseline)/(1.-baseline))
    return SLOT/(1.+push*(SLOT*TAP**taps/FAST[gait]-1.))


class Capture:
    """Capture a deliberate stick push without latching its first tiny sample."""
    def __init__(self):
        self.started=None
        self.peak=ZERO

    def take(self,cmd,now):
        if self.started is None:
            if not any(cmd):
                return ZERO
            self.started=now
        if effort(cmd)>=effort(self.peak):
            self.peak=cmd
        if any(cmd) and now-self.started<CAPTURE-1.e-9:
            return ZERO
        result=self.peak
        self.started=None
        self.peak=ZERO
        return result


def local(pose,point):
    return rz(-pose[2],sub(point,(pose[0],pose[1],0.)))


def signed_measurement(value):
    """RM points right. Its knee K moves toward the nose for positive h."""
    v = value.lower().replace(' ','').replace('°','deg')
    if v.endswith('mm'):
        x = float(v[:-2])
        need(math.isfinite(x) and abs(x)<G.L0,'Enter the fore/aft shift of K, in mm.')
        return deg(math.asin(x/G.L0))
    if v.endswith('deg'):
        return float(v[:-3])
    raise ValueError('Use signed units, e.g. +5mm or -6deg.')


def hip_scale(obj,data):
    j = TEST_JOINT
    need(isinstance(obj,dict) and obj.get('schema')=='spider.hip18.1' and
         obj.get('joint')==j and obj.get('pinout_sha256')==sit.digest(data) and
         obj.get('zero_ticks')==sit.centers(data)[j] and obj.get('lever_mm')==G.L0,
         'Hip reference or zero changed. Repeat '+START)
    delta,ang = obj.get('delta_ticks'),obj.get('angle_deg')
    need(type(delta) is int and delta==SAMPLE and type(ang) in (float,int)
         and math.isfinite(ang) and 0<abs(ang)<=workspace.HIP_DEG['RM'],
         'Check the right middle hip measurement and sign.')
    slope=delta/ang
    # Keep the original calibration sanity check independent of drive speed.
    # A near-zero displacement here usually means the wrong pivot was tracked.
    hi=math.floor(sit.PULSE_US[1]*min(sit.OSC_MHZ)/(c.P+1))
    lo=math.ceil(sit.PULSE_US[0]*max(sit.OSC_MHZ)/(c.P+1))
    span=abs(slope)*deg(math.atan2(SLOW_STRIDE,G.L0+G.L1))
    need(math.isfinite(slope) and all(lo+span<=z<=hi-span for name,z in sit.centers(data).items()
                                    if name.endswith('.h')),
         'Hip reference too small for one stride. Recheck units and measure at K.')
    return slope


def save_hip(fd,data):
    say('Only the RM hip was tested. Both rails commanded off. No zero edits.')
    say('Positive = CCW from above (RM knee moved FORWARD). Negative = CW (REARWARD).')
    say('Enter signed fore/aft movement of the knee pivot K, or the hip angle.')
    while True:
        text = cal.prompt(fd,'Measured at +{} ticks, e.g. +5mm or -6deg. Blank cancels'.format(SAMPLE))
        if text.lower() in ('','q'):
            return
        try:
            obj = dict(schema='spider.hip18.1',joint=TEST_JOINT,
                       pinout_sha256=sit.digest(data),zero_ticks=sit.centers(data)[TEST_JOINT],
                       lever_mm=G.L0,delta_ticks=SAMPLE,angle_deg=signed_measurement(text))
            slope = hip_scale(obj,data)
        except ValueError as e:
            say(e)
            continue
        say('RM.h {:+.3f} deg | {:+.4f} ticks/deg | shared by six hips.'.format(obj['angle_deg'],slope))
        answer=cal.prompt(fd,'Enter saves, redo re-enters, q cancels').lower()
        if answer=='q':
            return
        if answer:
            continue
        break
    need(cal.read(True)==data,'Centers changed. No save.')
    old = sit.read_json(HIP) if os.path.lexists(str(HIP)) else None
    need(old is None or old.get('schema')=='spider.hip18.1','Unrecognized hip18.json.')
    sit.write_json(HIP,obj,old)
    say('Saved',HIP)


class Robot:
    """Signed shared slopes, individual centers. Angles throughout IK are radians."""
    def __init__(self,args,live=False):
        self.data = data = cal.read(live)
        sit.complete(data)
        self.zero = sit.centers(data)
        self.profile = guard.load()
        self.limits = workspace.estimates()
        self.maps = sit.mappings(SimpleNamespace(csv=None,slide=False,knee=args.knee,
                                                  ankle=args.ankle),data)
        self.slope = {j:(tick-self.zero[j])/angle for j,(angle,tick) in self.maps.points.items()}
        self.hip = sit.read_json(HIP) if os.path.lexists(str(HIP)) else None
        if self.hip is not None:
            h = hip_scale(self.hip,data)
            for leg in LEGS:
                self.slope[leg+'.h'] = h
        elif live:
            raise ValueError('Walking needs the hip direction. First run '+START)
        # Reuse the Step 17 pulse envelope for these two PCA clocks.
        self.lo = math.ceil(sit.PULSE_US[0]*max(sit.OSC_MHZ)/(c.P+1))
        self.hi = math.floor(sit.PULSE_US[1]*min(sit.OSC_MHZ)/(c.P+1))
        for j,t in self.zero.items():
            need(self.lo<=t<=self.hi,j+' zero outside the Step 17 pulse envelope.')

    def signature(self):
        return self.data,self.maps,self.profile,self.hip

    def describe(self):
        say(guard.describe(self.profile))
        say('18 individual zeros | signed estimates in ticks/deg |',
            'k {:+.4f}  a {:+.4f}'.format(self.slope['RM.k'],self.slope['RM.a']),
            'h {:+.4f}'.format(self.slope['RM.h']) if self.hip else 'h unknown, geometry preview only')
        if not self.hip:
            say('Before powered walking run',START)
        say('Open loop. All hips assumed to turn the same way. Verify on a catch support.')

    def convert(self,q):
        actual,counts = {},{}
        for key in sit.KEYS:
            j = '.'.join(key)
            d = deg(q[key])
            if j not in self.slope:
                need(key[1]=='h' and self.hip is None,'Missing joint scale.')
                actual[key]=q[key]
                continue
            gain=self.slope[j]
            delta=round(d*gain)
            t=self.zero[j]+delta
            need(self.lo<=t<=self.hi and cal.pulse_count(t),j+' pulse outside Step 17 envelope.')
            counts[j]=t
            actual[key]=rad(delta/gain)
        return actual,counts if self.hip else None


class Check:
    """Test both ends of each move including rounding and asynchronous joint motion."""
    def __init__(self,robot):
        self.r = robot
        self.guard = guard.Guard(robot.profile)
        self.previous = None
        self.min_margin = math.inf
        self.max_change = self.max_h = 0.

    @staticmethod
    def solve(feet):
        solved=solve_body_targets(feet)
        return {(l,j):v for l in LEGS for j,v in zip(workspace.JOINTS,solved[l])}

    def frame(self,feet,air):
        return self.evaluate(self.solve(feet),air)

    def evaluate(self,q,air):
        actual,counts=self.r.convert(q)
        prev=self.previous
        if prev is None:
            need(all(abs(q[k])<1.e-8 for k in sit.KEYS) and
                 (counts is None or counts==self.r.zero),'First frame must be the 18 drawing zeros.')
        a,b=guard.span(prev.q if prev else q,q,prev.actual if prev else actual,actual)
        gap=self.guard.check(a,b,self.r.limits).reserve
        # Check the horizontal body origin with both ideal and rounded feet.
        margin=math.inf
        for config in (q,actual):
            stance={leg:body_fk(MOUNTS[leg],tuple(config[leg,j] for j in workspace.JOINTS))
                    for leg in LEGS if leg not in air}
            margin=min(margin,support(stance,ZERO)[1])
        need(margin>0.,'Body origin outside the modeled support polygon.')
        if prev and counts:
            change=max(abs(counts[j]-prev.counts[j]) for j in counts)
            self.max_change=max(change,self.max_change)
        self.max_h=max(self.max_h,max(abs(deg(actual[l,'h'])) for l in LEGS))
        self.min_margin=min(self.min_margin,margin)
        self.previous=FRAME(counts,margin,gap,q,actual)
        return self.previous


class Walker:
    """Each slot uses the body frame at lift as a local ground frame.

    Stance points stay fixed there. The current swing's touchdown is latched
    once. The origin is rebased at the next lift, with no reset of the feet.
    A complete single-cycle test aims all six feet at the *same* final body
    transform, so it ends at drawing zero without sliding the stance feet.
    """
    def __init__(self,check,gait='wave',once=False,report=say):
        self.check,self.say,self.once=check,report,once
        self.gait=self.selected=gait
        self.timing=schedule(gait)
        self.index=self.completed=0
        self.cycles=dict.fromkeys(GAITS,0)
        self.feet=dict(HOME)
        self.air=()
        self.batch=None
        self.wait_neutral=False
        self.active=False
        self.pause=0
        self.extra=0
        self.slot=SLOT
        self.taps=0
        self.carry=0.
        self.overruns=0
        self.notified=False
        self.phase=0.
        self.pose=ZERO
        self.planned_yaw=0.       # only the unpowered simulator uses this as a sensor
        self.field=False
        self.recent=[]
        self.state='STAND'
        self.frame=self.check.frame(self.feet,())

    def boost(self,count):
        if not count:
            return
        proposed=self.taps+count
        self.taps=min(MAX_TAPS,proposed)
        self.say('X | requested top speed {:.2f}% | all gaits, walking and turning | '
                 'next group'.format(100.*TAP**self.taps))
        if proposed>=MAX_TAPS:
            self.say('Minimum timing budget reached. Actual motion depends on joint travel.')

    def choose(self,count):
        if count:
            self.selected=GAITS[(GAITS.index(self.selected)+count)%len(GAITS)]
            if self.active or self.batch is not None:
                self.say('Circle | queued',self.selected.upper(),
                         'at cycle end.' if self.once else 'at touchdown.')
            else:
                self.switch()

    def switch(self):
        if self.gait==self.selected:
            return
        need(not self.air and not self.active,'Gait transition during swing.')
        self.gait=self.selected
        self.timing=schedule(self.gait)
        # Start with the group that includes the longest-waiting leg. With
        # no prior step this is exactly the original Step 9 group order.
        oldest=min(LEGS,key=lambda l:self.recent.index(l) if l in self.recent else -1)
        self.index=next((i for i,g in enumerate(self.timing.groups) if oldest in g),0) if self.recent else 0
        self.completed=0
        self.say('GAIT |',self.gait.upper(),'| all six targets down')

    def start(self,cmd,home_leg):
        n=len(self.timing.groups)
        self.home_leg=home_leg
        self.group=(home_leg,) if home_leg else self.timing.groups[self.index]
        self.origin=dict(self.feet)
        self.active=True
        self.tick=0
        self.phase=0.
        self.pose=ZERO
        self.air=self.group
        self.frozen=False
        self.schedule_step(cmd)
        if home_leg:
            target=ZERO
        else:
            horizon=1.-self.completed/n if self.once else 1.-self.timing.beta/2.
            # In FIELD, the translation stays straight as the body rotates.
            target=advance(ZERO,cmd,horizon,'world' if self.field else 'body')
        self.end={l:anchor(target,HOME[l]) for l in self.group}

    def schedule_step(self,cmd):
        # Latch X on lift. Carry partial frames to the following
        # groups so consecutive 5% taps do not round to the same cadence.
        self.group_taps=self.taps
        frames=SLOT if self.home_leg else period_frames(self.gait,cmd,self.group_taps)
        self.request=frames
        if frames>=SLOT-1.e-9:
            self.slot=SLOT
        else:
            self.slot=round(frames+self.carry)
            self.carry+=frames-self.slot
        self.duration=self.slot-max(1,round(self.slot*.1))
        self.gap=self.slot-self.duration
        self.apex_at=(self.duration+1)//2

    def retime(self,cmd):
        # A quick push can pass the dead zone before it reaches full stick.
        # Adjust time still to run, never the phase already executed.
        request=period_frames(self.gait,cmd,self.group_taps)
        if abs(request-self.request)<1.:
            return
        ratio=request/self.request
        self.request=request
        self.apex_at=self.tick+(self.apex_at-self.tick)*ratio
        self.duration=self.tick+(self.duration-self.tick)*ratio
        self.slot=round(self.duration)+max(1,round(.1*request))


    def propose(self,u,cmd):
        # Work in the local ground frame. A trial cannot mutate any pose,
        # touchdown, phase or collision history before it has been accepted.
        pose=self.pose
        path={leg:swing(self.origin[leg],self.end[leg],u,LIFT) for leg in self.group}
        if not self.frozen:
            ds=(smooth(u)-smooth(self.phase))/len(self.timing.groups)
            candidate=advance(pose,cmd,ds,'world' if self.field else 'body')
            # Changing gaits or reversing can leave a foot far behind.
            # Cap horizontal excursion in the body frame, including the
            # committed touchdown. Stance contacts stay fixed to the ground.
            if all(within(candidate,leg,self.end.get(leg,self.origin[leg])) for leg in LEGS) and all(
                    within(candidate,leg,path[leg]) for leg in self.group):
                pose=candidate
        feet={leg:local(pose,path.get(leg,self.origin[leg])) for leg in LEGS}
        return pose,feet,self.check.solve(feet)

    def advance_phase(self,cmd):
        # Retiming is local to a difficult part of the path. No clipping
        # individual joints, skipping the apex or forcing a faster I2C loop.
        limit=.5 if self.phase<.5 else 1.
        # Spread remaining travel over the samples left for this half.
        # When a joint needs extra time, keep sampling until touchdown.
        due=self.apex_at if limit==.5 else self.duration
        remaining=max(1,round(due)-self.tick)
        u=self.phase+(limit-self.phase)/remaining
        if remaining==1:
            u=limit
        for trial in range(12):
            pose,feet,q=self.propose(u,cmd)
            change=deg(max(abs(q[k]-self.frame.q[k]) for k in sit.KEYS))
            if change<MAX_JOINT_STEP-1.e-8:
                break
            u=self.phase+(u-self.phase)*min(.85,.96*MAX_JOINT_STEP/change)
        else:
            raise ValueError('Cannot find a continuous next gait frame.')
        frame=self.check.evaluate(q,self.group)
        if trial:
            self.extra+=1
        self.planned_yaw=wrap(self.planned_yaw+(pose[2]-self.pose[2]))
        self.pose,self.feet,self.frame=pose,feet,frame
        self.tick+=1
        self.phase=u
        if self.phase==1.:
            self.finish()
        return frame

    def finish(self):
        self.active=False
        self.air=()
        self.pause=max(1,self.slot-self.tick)
        if self.tick>=self.slot:
            self.overruns+=1
            if not self.notified:
                self.say('Joint travel needs extra time. Actual speed can be below the requested rate.')
                self.notified=True
        if self.home_leg:
            self.state='HOME'
            return
        for l in self.group:
            if l in self.recent:
                self.recent.remove(l)
            self.recent.append(l)
        self.index=(self.index+1)%len(self.timing.groups)
        self.completed+=1
        if self.completed==len(self.timing.groups):
            self.completed=0
            self.cycles[self.gait]+=1
            self.say('CYCLE |',self.gait.upper(),self.cycles[self.gait],'| all six targets down |',
                     'top setting {:.2f}%'.format(100.*TAP**self.taps))
            if self.once and self.batch is not None:
                self.batch=None
                self.wait_neutral=True
                need(all(distance(self.feet[l],HOME[l])<1.e-6 for l in LEGS),
                     'Single cycle failed to close.')
        if self.batch is None:
            self.switch()

    def step(self,cmd=ZERO,circles=0,home=False,heading=None):
        # The incoming translation is in the selected frame. Each swing
        # has its own fixed ground axes, aligned with the body at liftoff.
        field=heading is not None and not home
        if field:
            cmd=in_body(cmd,'world',heading)
        if home:
            cmd=ZERO
            self.batch=None
            self.once=False
        else:
            self.choose(circles)
        if self.pause:
            self.pause-=1
            return None
        if not self.active:
            home_leg=None
            if home:
                home_leg=next((l for l in LEGS if distance(self.feet[l],HOME[l])>1.e-6),None)
                if home_leg is None:
                    self.state='PARKED'
                    return None
            elif self.wait_neutral:
                if not any(cmd):
                    self.wait_neutral=False
                    self.say('READY |',self.gait.upper(),'| push either drive stick for another cycle.')
                self.state='STAND'
                return None
            elif self.batch is None:
                if not any(cmd):
                    if self.state!='STAND':
                        self.say('STAND | all feet down. Holding current stance.')
                    self.state='STAND'
                    return None
                if self.once:
                    self.batch=cmd
                    self.completed=0
                if self.state=='STAND':
                    self.say('WALK |',self.gait.upper())
            self.field=field
            if self.batch is not None:
                # One-shot steps share a predetermined final pose. Transform
                # the captured vector into each successive group's axes.
                cmd=self.batch
                if field:
                    cmd=rz(-cmd[2]*self.completed/len(self.timing.groups),cmd)
                self.batch_local=cmd
            self.start(cmd,home_leg)
        if self.batch is not None:
            cmd=self.batch_local
        elif self.field and not home:
            # in_body() used measured yaw. The pose yaw here is local
            # to this group, not the heading since startup.
            cmd=rz(self.pose[2],cmd)
        if not any(cmd):
            self.frozen=True
        self.state='HOME' if self.home_leg else ('LAND' if self.frozen else 'WALK')
        if not self.frozen and self.batch is None:
            self.retime(cmd)
        return self.advance_phase(cmd)


def within(pose,leg,p):
    x,y,_=local(pose,p)
    x0,y0,_=HOME[leg]
    return math.hypot(x-x0,y-y0)<=STRIDE+1.e-7


def distance(a,b):
    return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))


def simulated_cycle(robot,gait,cmd,once=False,taps=0,initial_heading=None):
    """Measure planned time, including adaptive substeps and landing gaps."""
    sim=Walker(Check(robot),gait,once,lambda *a:None)
    sim.boost(taps)
    count=0
    peak={l:0. for l in LEGS}
    target=1 if once else 2
    start=0
    while sim.cycles[gait]<target:
        heading=None if initial_heading is None else wrap(initial_heading+sim.planned_yaw)
        frame=sim.step(cmd,heading=heading)
        count+=1
        if frame is not None:
            for l in sim.group:
                peak[l]=max(peak[l],sim.feet[l][2]-HOME[l][2])
            if sim.phase==1. and sim.completed==0 and sim.cycles[gait]<target:
                start=count+sim.pause
        need(count<4*target*SLOT*len(sim.timing.groups),'Cycle did not finish.')
    need(min(peak.values())>LIFT-.01 and not sim.air,'Incomplete gait preview.')
    if once and robot.hip:
        need(sim.frame.counts==robot.zero,'Single cycle failed to close at the saved centers.')
    return (count+sim.pause-start)*DT,sim.check


def preview(robot):
    say('Step 18 v3 | Modeled speed at 40 updates/s, no X taps.')
    say('Gait     Stick   Stride    Cycle    Forward     Turn only   Peak hip   Gap bound')
    for gait in GAITS:
        for raw in (LIGHT,.50,1.):
            walk=command(0.,-raw,0.)
            turn=command(0.,0.,-raw)
            seconds,check=simulated_cycle(robot,gait,walk)
            rotating,rot_check=simulated_cycle(robot,gait,turn)
            gap=min(check.guard.minimum.reserve,rot_check.guard.minimum.reserve)
            say('{:7}   {:3.0%}  {:5.1f} mm  {:4.2f} s  {:5.1f} mm/s  {:5.2f} deg/s  '
                '{:5.1f} deg  {:5.1f} mm'.format(gait.upper(),raw,walk[0],
                seconds,walk[0]/seconds,deg(turn[2])/rotating,check.max_h,gap))
        simulated_cycle(robot,gait,command(0.,-1.,0.),once=True)
        simulated_cycle(robot,gait,command(0.,-1.,-1.),once=True,initial_heading=rad(90.))
    say('Each gait also closed a full single cycle. Peak hip includes the initial forward step.')
    say('FIELD | Forward + left turn closed in every gait from +90 deg. Simulated yaw only.')
    say('Check measured yaw with --practice --imu. Tap L1. Turn the chassis left and watch yaw rise.')
    say('X scales the requested top rates by 1.05 per tap. Light pace stays the same.')
    say('Actual ground speed, tracking, traction and servo load are unmeasured.')


class Buttons:
    """Count rising edges in the same drain as the Step 13 stop latch."""
    def __init__(self,dev,ec,keys):
        self.dev,self.ec=dev,ec
        self.codes=(keys['Circle'],keys['X'],keys['L1'])
        self.down=set()
        self.presses=dict.fromkeys(self.codes,0)

    def edge(self,code,down):
        if down:
            if code not in self.down:
                self.presses[code]+=1
            self.down.add(code)
        else:
            self.down.discard(code)

    def read(self):
        for event in self.dev.read():
            if event.type==self.ec.EV_KEY and event.code in self.codes and event.value in (0,1):
                self.edge(event.code,event.value==1)
            yield event

    def active_keys(self):
        keys=self.dev.active_keys()
        for code in self.codes:
            self.edge(code,code in keys)
        return keys

    def take(self):
        pair=tuple(self.presses[code] for code in self.codes)
        for code in self.codes:
            self.presses[code]=0
        return pair


class Radio(cal.z.BluetoothPad):
    """Keep the Step 16 hidraw freshness check and Step 13 live axis queries."""
    def __init__(self,stack,path,terminal):
        import wireless13 as bt
        node,dev,ec=bt.find_pad(stack,path)
        self.reader=bt.reader(node,dev,ec)
        self.profile=p=self.reader.profile
        keys=p['buttons']
        need(dev.info.bustype==p['device']['ids'][0]==bt.BT and
             p['axes']==[0,1,2,5] and p['signs']==[1,1,1,1] and
             keys['Circle']==306 and keys['X']==305 and keys['R1']==309 and keys['L1']==308,
             'Check the measured DualSense mapping with wireless13.py --check.')
        self._dev,self._ec,self.terminal=dev,ec,terminal
        self._stops={keys['R1']}
        self.buttons=Buttons(dev,ec,keys)
        self.reader.dev=self.buttons
        # The original stop latch now watches R1, including a tap between polls.
        # Leave every other program and both mapping files untouched.
        self.reader.stop_key=keys['R1']
        self.reader.latch_pose=True
        self.raw_keys=set()
        self.polling=False
        self.last_report=self.last_state=self.last_change=None
        self.fd=cal.open_reports(stack,bt,node,dev)
        need(self.fd is not None,'No Bluetooth report stream.')
        self.probe()
        need(self.fd is not None,'No fresh Bluetooth reports. Reconnect the controller.')
        self.begin()
        self.buttons.take()

    def sample(self,hip=False):
        state=self.get()
        if state.stop or state.pose:
            raise Stop('R1')
        line=None
        if select.select([self.terminal],[],[],0)[0]:
            raw=os.read(self.terminal,1024)
            line=raw.strip().lower()
            if not raw or line==b'q':
                raise Stop('Terminal stop')
        clicks,boosts,toggles=self.buttons.take()
        axes=state.lx,state.ly,state.rx
        need(all(math.isfinite(n) and -1.<=n<=1. for n in axes),'Invalid drive axis.')
        return Input((state.lx,0.,0.) if hip else command(*axes),clicks,boosts,line,toggles)


@contextmanager
def powered(bus,boards):
    """Own the GPIOs until both relay shutdown and PWM shutdown are attempted."""
    gpio=power.pair.driver()
    with power.pair.configured(gpio):
        unit=power.Supply(gpio,boards)
        bus.supply=unit
        unit.worker.start()
        try:
            c.verify(bus)
            yield unit
        finally:
            try:
                unit.off()
            finally:
                unit.closing.set()
                unit.worker.join()
                bus.supply=None


class Writer(sit.Output):
    """One complete validated posture per update. The first one is all zeros."""
    def __init__(self,bus,robot):
        super().__init__(bus,robot)
        self.ticks=None
        self.audits=0

    def write(self,counts):
        if self.bus is None:
            return
        if counts is None:
            if self.current:
                self.audit()
            return
        need(self.started or counts==self.plan.zero,'First command is not the saved stand pose.')
        blocks=sit.packets(counts)
        # Build all three bursts and validate both devices before writing.
        # No printing or sleeping between the knee, ankle and hip writes.
        dirty=[b for i,b in enumerate(blocks) if self.current is None or b!=self.current[i]]
        if dirty:
            if self.ticks is not None:
                for j,n in counts.items():
                    # Bound a discontinuity using the measured slope + rounding.
                    need(abs(n-self.ticks[j])<=math.ceil(abs(self.plan.slope[j])*MAX_JOINT_STEP),
                         'Unexpected frame discontinuity at '+j)
            for a in sorted(set(b[0] for b in dirty)):
                self.mode(a)
            self.started=True
            for a,r,b in dirty:
                self.bus.send(a,r,b)
            for b in dirty:
                self.check(b)
            self.current=blocks
            self.ticks=counts
        if not dirty or self.audits%6==0:
            self.audit()
        self.audits+=1


def shutdown(bus,out):
    if bus is None:
        return
    mask=signal.pthread_sigmask(signal.SIG_BLOCK,power.pair.STOPS)
    try:
        try:
            bus.supply.off()
        finally:
            out.close()
    finally:
        signal.pthread_sigmask(signal.SIG_SETMASK,mask)


def start_power(pad,bus,walker=None,orientation=None):
    # The explicit --live launch arms the program. No button or stale stick
    # position is used as a startup command.
    hip=walker is None
    quiet=None
    warned=False
    def poll():
        sample=pad.sample(hip)
        if walker:
            walker.choose(sample.circles)
            walker.boost(sample.boosts)
            orientation.request(sample.toggles,walker,not any(sample.command))
        return sample
    if orientation and orientation.sensor:
        orientation.sensor.calibrate(poll)
    while True:
        sample=poll()
        now=time.monotonic()
        centered=abs(sample.command[0])<DEAD if hip else not any(sample.command)
        if not centered:
            quiet=None
            if not warned:
                say('Center the drive sticks to start.')
                warned=True
        elif quiet is None:
            quiet=now
        elif now-quiet>=.15:
            break
        time.sleep(.012)
    if bus is not None:
        if orientation and orientation.sensor:
            c.verify(bus,report=False)   # check again after stationary calibration
        bus.supply.enable(poll,time)
        poll()
        bus.supply.beat()


def hip_check(pad,bus,data):
    j=TEST_JOINT
    zero=sit.centers(data)[j]
    need(0<zero<=zero+SAMPLE<=sit.PULSE_US[1]*min(sit.OSC_MHZ)/(c.P+1)
         and zero>=sit.PULSE_US[0]*max(sit.OSC_MHZ)/(c.P+1),'Check RM.h calibration.')
    out=cal.Output(bus,j,zero)
    say('HIP CHECK | Only RM.h | 0x41 ch10 | unload the right middle leg.')
    say('R1, q then Enter or Ctrl+C cuts power. Keep the base and leg supported.')
    try:
        start_power(pad,bus)
        out.set(zero)
        say('RM.h at zero. Record the knee pivot position from above.')
        say('Hold the LEFT stick RIGHT to add 12 ticks slowly. Center it to pause.')
        count=0
        due=time.monotonic()+.4
        returning=False
        while True:
            t=time.monotonic()
            s=pad.sample(True)
            if bus is not None:
                bus.supply.beat()
            if s.line==b'' and count==SAMPLE and not returning and t>=due:
                returning=True
                say('Returning RM.h to its saved zero.')
            if t>=due and (returning or (count<SAMPLE and s.command[0]>.60)):
                count+=-1 if returning else 1
                out.set(zero+count)
                due=time.monotonic()+.15
                say('RM.h |',zero+count,'ticks | +'+str(count))
                if count==SAMPLE:
                    say('Measure now. Center the stick, then press Enter to return and switch off.')
                if count==0 and returning:
                    break
            else:
                out.audit()
            time.sleep(.018)
        until=time.monotonic()+.4
        while time.monotonic()<until:
            pad.sample(True)
            if bus is not None:
                bus.supply.beat()
            out.audit()
            time.sleep(.015)
        out.final_check()
    finally:
        shutdown(bus,out)


def lowering_route(robot):
    """An optional terminal command for a normal shutdown, prepared with power off."""
    if not sit.SIT.is_file():
        return None
    try:
        saved=sit.read_json(sit.SIT)
        n=saved['drop_mm']
        name=saved['path']
        record=saved['calibration']
        need(saved['schema']=='spider.sitting17.1' and type(n) is int and
             0<n<=int(G.L2) and name in ('adaptive','planted','radial-slide') and
             record['pinout_sha256']==sit.digest(robot.data) and
             saved['standing_ticks']==robot.zero,'Saved contact or calibration changed.')
        maps=robot.maps
        if name=='radial-slide':
            maps=sit.shared_points(SimpleNamespace(slide=True,knee=maps.sources['RM.k']),
                                   sit.taught(robot.data)['points'],robot.zero)
        plan=sit.Plan(name,robot.profile,robot.data,maps,extrapolate=record['extrapolated'])
        need(n<=plan.last and saved['sitting_ticks']==plan.frames[n] and
             record==sit.snapshot(robot.data,plan),'Step 17 reference does not match.')
        route=[counts for i in range(n) for counts in plan.route(i,i+1)]
        prev=robot.zero
        for frame in route:
            need(all(abs(frame[j]-prev[j])<=1 for j in prev),'Noncontinuous descent.')
            prev=frame
        return route,n,name
    except (ArithmeticError,TypeError,ValueError,OSError,KeyError,AttributeError) as exc:
        say('Optional sit command unavailable |',exc)
        return None


def descend(pad,bus,out,route):
    frames,drop,name=route
    say('SIT | {} mm saved drop, {}. Keep feet clear. R1 cuts power.'.format(drop,name))
    need(bus is None or out.ticks==out.plan.zero,'Expected standing centers before lowering.')
    due=time.monotonic()
    index=0
    while True:
        start=time.monotonic()
        pad.sample()
        if bus is not None:
            bus.supply.beat()
        if start>=due:
            if index==len(frames):
                break
            out.write(frames[index])
            index+=1
            due=time.monotonic()+(sit.DT if index<len(frames) else .5)
        time.sleep(max(0.,DT-(time.monotonic()-start)))


def drive(pad,bus,walker,route,orientation):
    robot=walker.check.r
    out=Writer(bus,robot)
    slow=frames=0
    peak=0.
    parking=False
    capture=Capture()
    try:
        say('Step 18 v3 | 25% stick = precision pace. Push farther for longer, faster steps.')
        if walker.once:
            say('ONCE | Select speed in the first 0.20 s. Return to neutral before repeating.')
        say('Circle cycles WAVE -> RIPPLE -> TRIPOD. R1 or q then Enter cuts power.')
        say('X | +5% top speed per tap for all gaits. Restart resets to 100%.')
        say('Left stick moves. Right horizontal turns. Right vertical ignored.')
        if orientation.available:
            say('Tap L1 for FIELD or BODY. Field forward is the nose at READY.')
            say('Type zero and press Enter while standing still to reset field forward.')
            if orientation.simulated:
                say('SIM | Yaw follows planned turns. Use --practice --imu to measure real turns.')
        else:
            say('BODY only. No IMU. L1 is inactive.')
        if route:
            say('For a normal shutdown, center the sticks and type sit then Enter.')
            say('Use sit only on the tested surface with room to spread the feet and support to catch the body.')
        else:
            say('No matching Step 17 sitting record. Support the body before powering off.')
        start_power(pad,bus,walker,orientation)
        # Same three populated PCA bursts as sit17. No interpolation from a guessed pose.
        out.write(walker.frame.counts)
        say('STAND | 18 calibrated centers requested.' if bus is not None else
            'STAND preview | No servo commands.', 'Keep drive sticks centered until READY.')
        settle=time.monotonic()+.9
        armed=False
        while True:
            start=time.monotonic()
            event=pad.sample()
            if bus is not None:
                bus.supply.beat()
            if not parking:
                walker.boost(event.boosts)
                previously_held=orientation.hold
                if armed:
                    orientation.track(walker)
                    if orientation.hold and not previously_held:
                        capture=Capture()
                # A press in the same poll as an IMU fault cannot acknowledge it.
                if not orientation.hold or previously_held:
                    orientation.request(event.toggles,walker,not any(event.command))
            if not armed:
                walker.choose(event.circles)
                if start>=settle and not any(event.command):
                    orientation.track(walker)
                    orientation.reference=orientation.yaw
                    orientation.apply(walker)
                    armed=True
                    say('READY |',walker.gait.upper(),'|','FIELD' if orientation.field else 'BODY','|',
                        'push either drive stick for one complete cycle' if walker.once else 'center the sticks to land and stand')
                out.write(None)
            else:
                if event.line==b'sit' and not parking:
                    if route and not any(event.command):
                        say('LAND | Returning feet to their zero stance one at a time before sitting.')
                        parking=True
                    else:
                        say('Sit needs centered drive axes and a matching saved sitting record.')
                if not parking:
                    orientation.apply(walker)
                    if event.line==b'zero':
                        orientation.zero(walker,not any(event.command) and capture.started is None)
                    if bus is None:
                        orientation.status(start,event.command)
                cmd=ZERO if orientation.hold else event.command
                if (walker.once and not parking and not walker.wait_neutral and
                        not walker.pause and walker.batch is None):
                    cmd=capture.take(cmd,start)
                frame=walker.step(cmd,event.circles,parking,orientation.heading)
                if walker.state=='PARKED':
                    need(walker.frame.counts==robot.zero or bus is None,'Home angles do not match.')
                    descend(pad,bus,out,route)
                    return
                out.write(None if frame is None else frame.counts)
            cost=time.monotonic()-start
            peak=max(peak,cost)
            frames+=1
            slow+=int(cost>=DT)
            time.sleep(max(0.,DT-cost))
    finally:
        shutdown(bus,out)
        say('Ended | {} polls | {} at or above {:.0f} ms | peak {:.1f} ms'.format(
            frames,slow,DT*1000.,peak*1000.))
        say('Swing samples slowed for joint travel |',walker.extra,
            '| groups needing extra time',walker.overruns)
        say('Completed cycles |','  '.join('{} {}'.format(g,walker.cycles[g]) for g in GAITS))
        say('Minimum modeled support {:.1f} mm | {}'.format(
            walker.check.min_margin,walker.check.guard.report()))


def run(args):
    cal.validate_modules()
    if args.hip_check:
        data=cal.read(args.live)
        sit.complete(data)
        say('Step 18 | RM.h direction and scale | +{} ticks from {}'.format(
            SAMPLE,sit.centers(data)[TEST_JOINT]))
        if not (args.practice or args.live):
            say('Fully support the chassis with the legs unloaded. Then run',START)
            return
    else:
        robot=Robot(args,args.live)
        data=robot.data
        robot.describe()
        if not (args.practice or args.live):
            say('OFFLINE | No controller, relays or PWM. Simulating all three gaits.')
            preview(robot)
            return
        route=lowering_route(robot)
        walker=Walker(Check(robot),args.gait,args.once)
    say('LIVE | Keep clear. Stand will start on neutral.' if args.live and not args.hip_check else
        'LIVE | RM hip only. Keep clear.' if args.live else 'PRACTICE | No relays or PWM.')
    with sit.session() as fd:
        with ExitStack() as stack:
            bus=None
            sensor=None
            if args.live:
                bus=stack.enter_context(c.hardware())
                stack.enter_context(powered(bus,(0x41,) if args.hip_check else c.BOARDS))
                need(cal.read(True)==data,'Pinout changed while opening the session.')
                if not args.hip_check:
                    need(Robot(args,True).signature()==robot.signature(),'Calibration changed at startup.')
            if not args.hip_check and not args.body_only and (args.live or args.imu):
                # Practice owns the I2C lock but never opens GPIO or a PWM writer.
                sensor_bus=bus if args.live else stack.enter_context(c.hardware())
                sensor=HeadingIMU(stack,sensor_bus,args.wake)
            pad=Radio(stack,args.device,fd)
            if args.hip_check:
                hip_check(pad,bus,data)
            else:
                orientation=Orientation(sensor,simulated=args.practice and not args.imu)
                drive(pad,bus,walker,route,orientation)
            if bus is not None:
                c.verify(bus,report=False)
        if args.live:
            say('Both relays commanded LOW. Both boards FULL_OFF.')
            if args.hip_check:
                save_hip(fd,data)
        else:
            say('Practice complete. Calibration unchanged.')


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,allow_abbrev=False)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--live',action='store_true',help='Start powered operation on neutral')
    mode.add_argument('--practice',action='store_true',help='Use Bluetooth without servo power')
    parser.add_argument('--imu',action='store_true',help='Use real IMU with --practice (automatic with --live)')
    parser.add_argument('--wake',action='store_true',help='Temporarily wake a sleeping IMU during the session')
    parser.add_argument('--body-only',action='store_true',help='Run --live without IMU or L1 switching')
    parser.add_argument('--hip-check',action='store_true',help='Only measure the right middle hip')
    parser.add_argument('--once',action='store_true',help='One full gait cycle per stick excursion')
    parser.add_argument('--gait',choices=GAITS,default='wave',help='Initial gait')
    parser.add_argument('--device',default='auto',help='Bluetooth event node')
    parser.add_argument('--knee',help='If needed, choose a saved Step 17 knee reference')
    parser.add_argument('--ankle',help='If needed, choose a saved Step 17 ankle reference')
    args=parser.parse_args(argv)
    if args.body_only and (not args.live or args.hip_check or args.imu or args.wake):
        parser.error('--body-only needs --live walking without IMU options.')
    if (args.imu or args.wake) and (args.hip_check or not (args.live or args.practice and args.imu)):
        parser.error('IMU options need --live walking or --practice --imu.')
    if args.hip_check and args.once:
        parser.error('Choose the hip check or a walking test.')
    try:
        run(args)
        return 0
    except (Stop,KeyboardInterrupt) as exc:
        say('Stopped by operator or terminal signal.',str(exc))
        if args.live:
            say('Check that the servo rails are off. Support the body.')
        return 0
    except Exception as exc:
        if isinstance(exc,power.pair.Stop) and str(exc)=='Stop signal received.':
            say('Stop signal received. Verify both rails are off.' if args.live else str(exc))
            return 130
        if args.live:
            print('Support the body and verify servo power is off.',file=sys.stderr)
        print('Stopped.',str(exc) or repr(exc),file=sys.stderr)
        return 1


if __name__=='__main__':
    sys.exit(main())
