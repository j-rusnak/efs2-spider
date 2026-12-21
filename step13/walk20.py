#!/usr/bin/env python3
"""Spider Robot / Step 20 v5. Tilt-compensated steering on level ground. Python 3.6+.

Put this file beside sit17.py v4, hip18.json and the Step 13-16 modules.
  python3 walk20.py                     offline direction and gait preview
  python3 walk20.py --pad-check         DualSense motion only, no robot hardware
  python3 walk20.py --practice          DualSense + robot IMU, no GPIO or PWM
  python3 walk20.py --live --once       one cycle per stick excursion
  python3 walk20.py --live              continuous walking
  python3 walk20.py --live --body-only  skip both IMUs, stick up follows the nose
  python3 walk20.py --hip-check --live  original RM.h measurement only, unloaded

Point the controller's USB-C edge and the nose the same way as seen from
above. Keep both still until READY. Their tilts can differ. After calibration,
fresh samples confirm both are still before heading tracking starts. --live will stand
automatically on neutral. Start in the tested sitting pose with hips aligned,
support the chassis against a drop, keep clear and have a physical cutoff.
R1, q then Enter, Ctrl+C or controller loss cuts power and can drop the robot.
If either IMU fails after stand starts, the current swing finishes with
power on. Center the sticks until READY, then give a new BODY command.
Heading and tilt checks stay off for the rest of that run. Restart to use
PAD again. Use --body-only with --practice or --live to skip IMU setup.
This still requires a working Bluetooth link and all normal output checks.
If the chassis was already too steep to drive when tracking failed, it
stays on hold. Support it before cutting power and checking its position.
The 40 Hz gait loop also samples the IMU between work phases and during
idle time. A gap exceeding 40 ms invalidates the heading. Exit prints
separate timing for controller input, gait planning, PWM and IMU reads.

Start in BODY. Tap L1 for PAD, then tap again for BODY. Mode changes wait
for centered sticks and landing. In PAD, up follows the direction the USB-C
edge points in the room. Right and left are relative to that direction too.
Both headings are projected onto the horizontal plane. A nearly vertical
forward axis pauses steering. Lower it and center both sticks to recover.
Rotating the controller alone cannot start a step.
Right horizontal still turns the robot. Right vertical stays unused. For drift,
align nose and controller again at rest and type zero then Enter in either mode.
Circle cycles Wave, Ripple, Tripod. X increases the requested top rate by 5%.
In continuous mode the direction updates every control tick. --once captures
the strongest input over 0.20 s, then commits to the heading at launch for
one closed cycle. Recenter before repeating. Type sit at rest for a saved,
validated Step 17 descent. No absolute compass, leveling or contact sensing.

Walking reads DualSense Bluetooth calibration report 0x05 to enable full
0x31 reports. If an older program stops seeing the gamepad, disconnect and
reconnect Bluetooth after exit, before running it. No pairing or mapping edits.
"""
import argparse
import fcntl
import struct
import zlib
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
    from direction import advance, anchor, axis, sticks
    import imu_check13 as imu
    from imu_calibrate13 import HZ, DURATION, identify, load_profile, still
    from imu_tilt13 import ATTEMPTS, SETTLE
    from attitude11 import Observer, force_angles, norm, orthogonal, unit, weight, raw_units
    from rigid import mm, mv, rpy
    from gait import schedule
    from statics import cross, support
    import workspace
except ImportError as exc:
    sys.exit('Install in ~/spider_robot/step13 with the Step 13 IMU scripts and Step 17 v4. '+str(exc))

GAITS = ('wave','ripple','tripod')
HOME = home_targets()
RADIUS = max(math.hypot(x,y) for x,y,z in HOME.values())
HIP = Path(__file__).resolve().with_name('hip18.json')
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
START = 'python3 walk20.py --hip-check --live'
PROFILE = Path(__file__).resolve().with_name('imu_level13.json')
MAX_IMU_DT = .040           # Step 13 observer limit, using actual timestamps
MIN_FORWARD = .34           # existing projection guard, about 70 degrees of pitch


class Stop(Exception):
    """Operator requested an immediate cut."""


class SampleGap(ValueError):
    """Discard a broken sample sequence. Retry only before enabling either rail."""


def command(lx,ly,rx):
    """Drive-frame mm, mm and radians per cycle. No stick angle snapping."""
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


def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))


def can_align(force):
    # At rest the accelerometer gives world up in device coordinates.
    # Its YZ length equals the length of forward projected onto the floor.
    _,y,z=unit(force)
    return math.hypot(y,z)>=MIN_FORWARD


def floor_heading(R):
    """Azimuth of the device's +X axis, with roll and pitch already applied."""
    x,y=R[0][0],R[1][0]
    need(math.isfinite(x) and math.isfinite(y),'Invalid heading estimate.')
    # Keep integrating the full rotation through the pole. Never guess a
    # direction from noisy atan2 inputs or steer from a stale sample.
    return math.atan2(y,x) if math.hypot(x,y)>=MIN_FORWARD else None


class DriveMode:
    """The two gyros start aligned. L1 selects a frame, never a new zero."""
    def __init__(self,report=say,body_only=False):
        self.field=False  # Walker uses field integration for a PAD command.
        self.zero=0.
        self.pending=False
        self.body_only=body_only
        self.say=report

    def disable_heading(self):
        self.body_only=True
        self.field=self.pending=False

    def update(self,presses,at_rest):
        if self.body_only:
            if presses:
                self.say('BODY only | Restart with working IMUs to use L1.')
            return
        if presses%2:
            self.pending=not self.pending
            if not self.pending:
                self.say('L1 | Canceled pending mode change.')
            elif not at_rest:
                self.say('L1 | Center the sticks. Mode will change when all feet are down.')
        if self.pending and at_rest:
            self.pending=False
            self.field=not self.field
            self.say('L1 | PAD | Stick up follows the controller.' if self.field else
                     'L1 | BODY | Stick up follows the nose.')

    def relative(self,robot,pad):
        # Positive angles turn left. This is the pad's yaw in robot axes.
        need(math.isfinite(pad) and math.isfinite(robot),'Invalid controller or robot heading.')
        return wrap((pad-robot)-self.zero)

    def resolve(self,cmd,robot,pad):
        # R_BC = R_WB^T R_WC. The final element is the right-stick turn.
        return rz(self.relative(robot,pad),cmd) if self.field else cmd

    def recenter(self,robot,pad,at_rest):
        if self.body_only:
            self.say('BODY only | Heading is off. Nothing to zero.')
            return
        if not at_rest:
            self.say('Center sticks and wait for all feet down before zeroing.')
            return
        need(math.isfinite(pad) and math.isfinite(robot),'Invalid controller or robot heading.')
        self.zero=wrap(pad-robot)
        self.say('ZERO | Controller and robot treated as parallel.')

    def display(self,cmd,robot,pad):
        x,y,w=cmd
        names=('FORWARD','FORWARD-LEFT','LEFT','BACK-LEFT',
               'BACK','BACK-RIGHT','RIGHT','FORWARD-RIGHT')
        label=names[round(math.atan2(y,x)*4/math.pi)%8] if math.hypot(x,y) else 'STILL'
        def shown(value):
            return 0. if abs(value)<.05 else value
        source='BODY | headings off' if self.body_only else (
            '{} | pad {:+6.1f}  robot {:+6.1f}  difference {:+6.1f} deg'.format(
                'PAD' if self.field else 'BODY',shown(deg(pad)),shown(deg(robot)),
                shown(deg(self.relative(robot,pad)))))
        self.say('{} | body {} | forward {:+5.1f}  left {:+5.1f} mm | turn {:+5.1f} deg/cycle'.format(
            source,label,shown(x),shown(y),shown(deg(w))))


# Sony CFI-ZCT1W / standard DualSense. Linux hid-playstation.c,
# dualsense_input_report and dualsense_get_calibration_data. HID BT input
# includes report ID and transport byte before the common payload.
DS_BT_ID=0x31
DS_BT_LEN=78
DS_TICKS=3000000.           # DualSense internal clock, 32 bits
DS_MAX_GAP=.080             # do not steer from old inertial data
DS_FEATURE=(3<<30)|(41<<16)|(ord('H')<<8)|7  # Linux HIDIOCGFEATURE(41)


def valid_crc(data,seed):
    return (zlib.crc32(bytes([seed])+data[:-4]) & 0xffffffff)==struct.unpack_from('<I',data,len(data)-4)[0]


def pad_scales(fd,body_only=False):
    """GET the factory trim. On Bluetooth this also requests the full input stream."""
    buf=bytearray(41)
    buf[0]=5
    try:
        n=fcntl.ioctl(fd,DS_FEATURE,buf,True)
    except OSError as exc:
        # Some hosts already stream full reports but cannot read the
        # factory table. Accept only CRC-checked full reports below.
        say('DualSense | Feature 0x05 unavailable,',exc)
        if body_only:
            return None
        say('Using nominal 16 counts/(deg/s) and 8192 counts/g. Check the 90 degree test.')
        return (1./16.,)*3,(1./8192.,)*3,ZERO
    need(n==41 and buf[0]==5 and valid_crc(buf,0xa3),'Invalid DualSense Bluetooth calibration report.')
    if body_only:
        return None  # still request and verify full reports, no calibration needed
    vals=struct.unpack_from('<17h',buf,1)
    speed=vals[9]+vals[10]
    gains=[]
    scales=[]
    offsets=[]
    for i in range(3):
        pos,neg=vals[3+2*i:5+2*i]
        span=abs(pos-vals[i])+abs(neg-vals[i])
        need(span>0 and .03<speed/span<.10,'Invalid DualSense gyro calibration.')
        gains.append(speed/span)
        hi,lo=vals[11+2*i:13+2*i]
        need(10000<hi-lo<24000,'Invalid DualSense acceleration calibration.')
        scales.append(2./(hi-lo))
        offsets.append(.5*(hi+lo))
    say('DualSense | Factory sensor scales loaded.')
    return tuple(gains),tuple(scales),tuple(offsets)


def pad_frame(v):
    # DualSense +X right, +Y up, +Z toward the user. Express in the
    # robot convention +X forward (USB-C edge), +Y left, +Z up.
    return -v[2],-v[0],v[1]


def gyro_rotation(omega,dt):
    """Rodrigues rotation only, without computing a translation for each HID report."""
    x,y,z=omega[0]*dt,omega[1]*dt,omega[2]*dt
    t=math.sqrt(x*x+y*y+z*z)
    s=math.sin(t)/t if t else 1.
    c=2.*(math.sin(.5*t)/t)**2 if t else .5
    return ((1.-c*(y*y+z*z), c*x*y-s*z, c*x*z+s*y),
            (c*x*y+s*z, 1.-c*(x*x+z*z), c*y*z-s*x),
            (c*x*z-s*y, c*y*z+s*x, 1.-c*(x*x+y*y)))


class PadMotion:
    """Estimate horizontal heading from all BT samples, even between control ticks."""
    def __init__(self,scales):
        self.disabled=scales is None
        if not self.disabled:
            self.gains,self.scales,self.offsets=scales
        self.tick=None
        self.fresh=None
        self.elapsed=0.
        self.last=None
        self.collecting=False
        self.R=None
        self.failure=None
        self.yaw=0.

    def disable(self):
        # Retain the report clock. A duplicate packet must never refresh
        # the Bluetooth watchdog, even with inertial processing turned off.
        self.disabled=True
        self.collecting=False
        self.R=None

    def begin_bias(self):
        self.R=None
        self.collecting=True
        self.start=self.elapsed
        self.count=0
        self.sums=[0.]*6
        self.low=[math.inf]*6
        self.high=[-math.inf]*6

    def finish_bias(self):
        # Accumulate during the still window so the handoff to the robot
        # observer has constant cost even at a high Bluetooth report rate.
        need(self.count>=80 and self.elapsed-self.start>=2.,
             'Too few DualSense motion samples in the stationary window.')
        avg=tuple(v/self.count for v in self.sums)
        a,w=avg[:3],avg[3:]
        worst=tuple(max(x-lo,hi-x) for x,lo,hi in zip(avg,self.low,self.high))
        need(.88<norm(a)<1.12 and norm(worst[:3])<.07 and
             norm(w)<rad(10.) and norm(worst[3:])<rad(4.),
             'Keep the DualSense motionless during startup. Tilt is OK.')
        need(any(worst[:3]) and any(worst[3:]),'DualSense motion samples appear frozen.')
        self.collecting=False
        if not can_align(a):
            say('WAIT | USB-C edge points nearly straight up or down. Aim it across the floor and hold still.')
            return False
        self.bias=w
        self.still_accel=a
        self.align()
        say('DualSense | {} still samples | bias XYZ {:+.2f} {:+.2f} {:+.2f} deg/s.'.format(
            self.count,*map(deg,w)))
        return True

    def align(self):
        self.R=rpy(*force_angles(self.still_accel),0.)
        self.previous=self.last[1]
        self.yaw=0.

    def feed(self,data,now):
        gx,gy,gz,ax,ay,az,tick=struct.unpack_from('<6hI',data,17)
        dt=0. if self.tick is None else ((tick-self.tick)&0xffffffff)/DS_TICKS
        if self.tick is not None and dt==0.:
            return False
        self.tick=tick
        self.fresh=now
        if self.disabled or self.failure:
            return True
        # Only the orientation math is optional. Framing, checksum, R1
        # and validation of stick input remain fatal on error.
        try:
            self.integrate((gx,gy,gz,ax,ay,az),dt)
        except power.pair.Stop:
            raise
        except (ValueError,ArithmeticError) as exc:
            self.failure='DualSense orientation error. {}'.format(exc)
        return True

    def integrate(self,raw,dt):
        if dt>DS_MAX_GAP and (self.collecting or self.R is not None):
            self.failure='DualSense motion gap {:.1f} ms.'.format(1000.*dt)
            return
        self.elapsed+=dt
        if min(raw)<=-32768 or max(raw)>=32767 or not any(raw[3:]) or all(x==-1 for x in raw):
            self.failure='Invalid or clipped DualSense motion sample.'
            return
        a=pad_frame(tuple((v-b)*k for v,b,k in zip(raw[3:],self.offsets,self.scales)))
        w=pad_frame(tuple(rad(v*k) for v,k in zip(raw[:3],self.gains)))
        if self.last is None or self.last[0]!=a:
            self.accel_at=self.elapsed
        if self.last is None or self.last[1]!=w:
            self.gyro_at=self.elapsed
        self.last=(a,w)
        if self.elapsed-min(self.accel_at,self.gyro_at)>.3:
            self.failure='DualSense motion data stopped changing.'
            return
        if self.collecting:
            self.count+=1
            for i,v in enumerate(a+w):
                self.sums[i]+=v
                self.low[i]=min(self.low[i],v)
                self.high[i]=max(self.high[i],v)
        if self.R is None:
            return
        # Gyro integration on SO(3). Use gravity for roll and pitch only,
        # with less weight during hand acceleration. Keep yaw unwrapped
        # internally as a rotation matrix. No tilt-to-steer mapping.
        omega=tuple(.5*(v+u)-b for v,u,b in zip(w,self.previous,self.bias))
        self.previous=w
        trust=weight(norm(a),.04,.18)
        if trust:
            e=cross(unit(a),self.R[2])
            omega=tuple(v+1.5*trust*c for v,c in zip(omega,e))
        self.R=orthogonal(mm(self.R,gyro_rotation(omega,dt)))
        self.yaw=floor_heading(self.R)

    def fresh_report(self):
        return self.fresh is not None and time.monotonic()-self.fresh<=DS_MAX_GAP

    def check(self):
        need(not self.disabled,'DualSense heading disabled.')
        need(not self.failure,self.failure)
        need(self.fresh_report(),'DualSense motion is stale. Check the Bluetooth link.')

    def heading(self):
        self.check()
        need(self.R is not None,'No calibrated DualSense heading.')
        return self.yaw


class Heading:
    """Use the same locked I2C bus as the PWM writer, on the control thread.

    Sample timestamps are transfer midpoints. A stationary window determines
    the gyro bias for this run. Gravity can correct tilt but cannot fix yaw.
    """
    def __init__(self,stack,bus,args):
        self.bus=bus
        self.live=args.live
        self.addr=args.address
        self.ranges=stack.enter_context(imu.opened(bus,self.addr,HZ,wake=args.wake))
        config=imu.configuration(bus,self.addr,HZ)
        device=identify(bus,SimpleNamespace(address=self.addr,bus=1))
        self.mount=load_profile(str(PROFILE),device)
        self.config=config
        self.audit=list(zip((imu.WHO,imu.PWR,0x6c,0x1c,0x1b,0x1a,0x19),config))
        self.index=0
        self.last=None
        self.peak=0.
        self.handoff=0.
        self.obs=None
        # Aim for two readings per nominal gait tick. HZ was validated
        # against the IMU setup. Be conservative for a slow sample divider.
        self.period=max(.5*DT,min(1./HZ,(config[-1]+1)*.001))
        self.tracking=False
        self.extra=0
        self.prefetched=False
        self.failure=None
        self.max_read=0.
        self.max_gap=0.
        self.slowest='-'
        self.phase='setup'
        say('IMU | bus 1 | address 0x{:02x} | WHO_AM_I 0x{:02x} | level profile loaded.'.format(
            self.addr,config[0]))

    def read(self, *, new_series=False):
        a=time.monotonic()
        block=self.bus.read_i2c_block_data(self.addr,imu.DATA,14)
        b=time.monotonic()
        self.max_read=max(self.max_read,b-a)
        need(0.<=b-a<.020,'Slow IMU transaction. {:.1f} ms.'.format((b-a)*1000.))
        row=imu.unpack14(block,(a+b)*.5,*self.ranges)
        counts=row.accel+row.gyro
        if min(counts)<=-32768 or max(counts)>=32767:
            clipped=', '.join('{}={}'.format(k,v) for k,v in zip(('ax','ay','az','gx','gy','gz'),counts)
                              if v<=-32768 or v>=32767)
            raise ValueError('Robot IMU clipped {} (ranges +/-{} g, +/-{} deg/s).'.format(
                clipped,row.ar,row.gr))
        need(any(row.accel),'Empty acceleration sample.')
        if self.last is not None:
            gap=row.t-self.last.t
            need(gap>0.,'IMU clock did not advance.')
            if new_series:
                # Validation, register reads and terminal I/O separate two
                # stationary windows. No orientation update crosses this gap.
                need(self.obs is None,'Cannot skip a sample during tracking.')
            else:
                self.peak=max(self.peak,gap)
                if self.tracking and gap>self.max_gap:
                    self.max_gap,self.slowest=gap,self.phase
                if gap>MAX_IMU_DT+1.e-9:
                    raise SampleGap('IMU sample gap {:.1f} ms. At {} | sensor read {:.1f} ms.'.format(
                        gap*1000.,self.phase,1000.*(b-a)))
        if self.last is None or row.accel!=self.last.accel:
            self.accel_at=row.t
        if self.last is None or row.gyro!=self.last.gyro:
            self.gyro_at=row.t
        need(row.t-min(self.accel_at,self.gyro_at)<.2,'Frozen IMU stream.')
        self.last=row
        return row

    def start_tracking(self,pad,bias):
        """Seed both headings from rest, after the expensive startup work.

        The first robot sample is independent of the previous window. Require
        a short continuous run on the new clock before the existing neutral
        check. Retain the full 2.5 s bias estimates and the measured tilt.
        """
        motion=pad.motion
        tick=motion.tick
        for i in range(3):
            if i:
                time.sleep(max(0.,due-time.monotonic()))
            pad.sample()  # R1, lost radio and corrupt reports remain fatal.
            motion.check()
            row=self.read(new_series=i==0)
            if not i:
                self.handoff=row.t-bias.start
                due=row.t
            due+=DT  # verify at the walking loop's 40 Hz cadence
            a,w=raw_units(row)
            need((row.ar,row.gr)==(bias.ar,bias.gr),'IMU ranges changed after calibration.')
            need(norm(sub(a,bias.mean_force))<.04 and norm(sub(w,bias.bias))<rad(2.),
                 'Startup motion on robot. Keep it still until READY.')
            a,w=motion.last
            need(norm(sub(a,motion.still_accel))<.07 and norm(sub(w,motion.bias))<rad(4.),
                 'Startup motion on controller. Keep it still until READY.')
        need(motion.tick!=tick,'No fresh DualSense motion after calibration.')
        need(time.monotonic()-row.t<.020,'Stale IMU read after calibration.')
        # The observer's first delta must start at the actual last sample,
        # never at the old calibration time or a synthetic/clamped timestamp.
        self.obs=Observer(bias._replace(start=row.t),R_BI=self.mount,max_dt=MAX_IMU_DT)
        motion.align()

    def calibrate(self,pad):
        self.obs=None
        pad.motion.R=None
        say('Aim the USB-C edge and nose the same way from above. Keep both still until READY. Tilt is OK.')
        say('Checking both gyros before enabling the relays. R1 stops.')
        def window(seconds):
            rows=[]
            due=time.monotonic()
            while True:
                delay=due-time.monotonic()
                if delay>0.:
                    time.sleep(delay)
                pad.sample()  # Honor stops and radio loss. Ignore all startup mode presses.
                pad.motion.check()
                row=self.read(new_series=not rows)
                rows.append(row)
                if row.t-rows[0].t>=seconds:
                    return rows
                due=max(due+1./HZ,time.monotonic())

        window(SETTLE)
        attempt=0
        while True:
            pad.motion.begin_bias()
            rows=window(DURATION)
            try:
                bias=still(rows)
                up=mv(self.mount,bias.mean_force)
                if not can_align(up):
                    say('WAIT | Robot nose nearly vertical. Reposition, align both directions and hold still.')
                    continue
                need(imu.configuration(self.bus,self.addr,HZ)==self.config,'IMU settings changed at startup.')
                # Drain reports accumulated during validation while we are still
                # checking for motion, before doing per-packet gyro integration.
                pad.sample()
                pad.motion.check()
                if not pad.motion.finish_bias():
                    continue
                say('TILT | roll / pitch in deg | robot {:+.1f} / {:+.1f} | pad {:+.1f} / {:+.1f}'.format(
                    *map(deg,force_angles(up)+force_angles(pad.motion.R[2]))))
                say('IMU | Gyro bias XYZ {:+.3f} {:+.3f} {:+.3f} deg/s.'.format(*map(deg,bias.bias)))
                self.start_tracking(pad,bias)
            except power.pair.Stop:
                raise
            except ValueError as exc:
                if not str(exc).startswith(('Startup rotation','Startup force','Startup motion',
                                            'Acceleration varied','Tilt drifted','Keep the DualSense')):
                    raise
                attempt+=1
                say('IMU | Trial {}/{} rejected |'.format(attempt,ATTEMPTS),exc)
                if attempt==ATTEMPTS:
                    raise ValueError('No stationary gyro window. Leave servo power off and retry.')
                continue
            return

    def service(self,phase):
        """Sample on the same bus owner, never in parallel with a servo transaction.

        Each additional sample advances the observer once at its measured
        time. Report any fault at the next control boundary, before accepting
        another command. Shutdown signals always interrupt immediately.
        """
        if not self.tracking or self.failure is not None:
            return
        if time.monotonic()<self.last.t+self.period:
            return
        self.phase=phase
        try:
            row=self.read()
            self.obs.step(row)
            need(time.monotonic()-row.t<.020,'Stale IMU read.')
            self.prefetched=True
            self.extra+=1
        except power.pair.Stop:
            raise
        except (ValueError,TypeError,OSError,ArithmeticError) as exc:
            self.failure=exc

    def wait(self,deadline):
        """Spend spare frame time on a real reading, keeping the original deadline."""
        if self.tracking and self.failure is None:
            due=self.last.t+self.period
            if due<deadline:
                delay=due-time.monotonic()
                if delay>0.:
                    time.sleep(delay)
                self.service('idle')
        time.sleep(max(0.,deadline-time.monotonic()))

    def update(self):
        if self.failure is not None:
            raise self.failure
        if self.tracking:
            self.phase='controller poll'
        # A recent interleaved sample already went through the observer.
        # Do not integrate it twice or read the same register burst again.
        recent=self.prefetched and time.monotonic()-self.last.t<.010
        row=self.last if recent else self.read()
        self.prefetched=False
        # Check one register per update so even a silent range change or
        # sleep/reset is detected without polling seven registers per tick.
        reg,value=self.audit[self.index]
        self.index=(self.index+1)%len(self.audit)
        need(imu.read_reg(self.bus,self.addr,reg)==value,'IMU configuration changed.')
        fix=self.obs.fix if recent else self.obs.step(row)
        need(time.monotonic()-row.t<.020,'Stale IMU read.')
        # A chassis on its side or overturned cannot use the standing
        # sequence even if its nose still has a horizontal projection.
        if self.live and fix.R[2][2]<MIN_FORWARD:
            return None
        return floor_heading(fix.R)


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
        self.interrupted=False
        self.field=False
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

    def integrate(self,pose,cmd,ds):
        """Advance in the ground frame fixed at this group's lift.

        BODY follows a constant body twist. A held PAD direction stays
        straight during a robot turn, for touchdown prediction and motion.
        """
        if not self.field:
            return advance(pose,cmd,ds)
        if self.once:
            # The batch is in the launch frame. Each new group rebases
            # the ground axes by the turn completed since launch.
            angle=-cmd[2]*self.completed/len(self.timing.groups)
        else:
            # The input was just rotated into the instantaneous body frame
            # using both gyros. Express it in the current group's ground axes.
            angle=pose[2]
        return advance(pose,rz(angle,cmd),ds,frame='world')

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
        elif self.once:
            target=self.integrate(ZERO,self.batch,1.-self.completed/n)
        else:
            target=self.integrate(ZERO,cmd,1.-self.timing.beta/2.)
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
            candidate=self.integrate(pose,cmd,ds)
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
        self.pose,self.feet,self.frame=pose,feet,frame
        self.tick+=1
        self.phase=u
        if self.phase==1.:
            self.finish()
        return frame

    def hold_heading(self):
        # Keep the committed touchdown. Only a fresh command can start
        # another group, including in single-cycle mode.
        if self.batch is not None:
            self.batch=None
            self.completed=0
            self.interrupted=True
        self.wait_neutral=False

    def displaced_leg(self):
        return next((l for l in LEGS if distance(self.feet[l],HOME[l])>1.e-6),None)

    def finish_cycle(self):
        self.completed=0
        self.cycles[self.gait]+=1
        self.say('CYCLE |',self.gait.upper(),self.cycles[self.gait],'| all six targets down |',
                 'top setting {:.2f}%'.format(100.*TAP**self.taps))
        if self.once:
            self.batch=None
            self.interrupted=False
            self.wait_neutral=True
            need(self.displaced_leg() is None,'Single cycle failed to close.')
        self.switch()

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
            if self.batch is not None and self.displaced_leg() is None:
                self.finish_cycle()
            return
        for l in self.group:
            if l in self.recent:
                self.recent.remove(l)
            self.recent.append(l)
        self.index=(self.index+1)%len(self.timing.groups)
        self.completed+=1
        if self.completed==len(self.timing.groups):
            # An interrupted stance can limit travel on a later reversal.
            # Complete that new --once command by returning displaced feet
            # one at a time using the existing checked parking trajectory.
            if self.batch is not None and self.interrupted and self.displaced_leg() is not None:
                self.say('RECOVERY | Returning displaced feet one at a time to finish this cycle.')
                return
            self.finish_cycle()
        elif self.batch is None:
            self.switch()

    def step(self,cmd=ZERO,circles=0,home=False):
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
                home_leg=self.displaced_leg()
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
            elif self.completed==len(self.timing.groups):
                home_leg=self.displaced_leg()
                need(home_leg is not None,'Missing recovery target.')
            self.start(ZERO if home_leg else self.batch or cmd,home_leg)
        if self.home_leg:
            cmd=ZERO
        elif self.batch is not None:
            cmd=self.batch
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


def simulated_cycle(robot,gait,cmd,once=False,taps=0):
    """Measure planned time, including adaptive substeps and landing gaps."""
    sim=Walker(Check(robot),gait,once,lambda *a:None)
    sim.boost(taps)
    count=0
    peak={l:0. for l in LEGS}
    target=1 if once else 2
    start=0
    while sim.cycles[gait]<target:
        frame=sim.step(cmd)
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
    say('Step 20 | PAD | left stick up at 25% | angles positive left, mm per cycle')
    mode=DriveMode()
    mode.update(1,True)
    for controller,robot_deg in [(0,0),(90,0),(-90,0),(0,90),(90,90),(90,-90)]:
        x,y,_=mode.resolve(command(0.,-LIGHT,0.),rad(robot_deg),rad(controller))
        say('Pad {:+4d} | robot {:+4d} deg | forward {:+5.1f} | left {:+5.1f}'.format(
            controller,robot_deg,x,y))
    say('Modeled speed at 40 updates/s, no X taps.')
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
    say('Each gait also closed a full single cycle. Peak hip includes the initial forward step.')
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
        counts=tuple(self.presses[code] for code in self.codes)
        for code in self.codes:
            self.presses[code]=0
        return counts


class Radio(cal.z.BluetoothPad):
    """Keep the Step 16 hidraw freshness check and Step 13 live axis queries."""
    def __init__(self,stack,path,terminal,hip=False,body_only=False):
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
        # A generic Linux HID driver may stop producing evdev stick events
        # in extended mode. Read motion, buttons and axes from one validated
        # packet source and keep the existing evdev R1 latch as a second stop.
        if hip:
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
        self.axes=None
        self.motion=None
        if not hip:
            need((dev.info.vendor,dev.info.product)==(0x054c,0x0ce6),
                 'Expected the standard Sony DualSense Bluetooth gamepad (054c:0ce6).')
            limits={k:(lo,hi) for k,lo,hi in p['device']['ranges']}
            self.centers=tuple(255.*(mid-limits[k][0])/(limits[k][1]-limits[k][0])
                               for k,mid in zip(p['axes'][:3],p['centers'][:3]))
            self.motion=PadMotion(pad_scales(self.fd,body_only))
        self.probe()
        need(self.fd is not None,'No full Bluetooth input stream. Reconnect and try --pad-check.')
        if self.motion is not None and not self.motion.disabled:
            self.motion.check()
            say('DualSense | Live 0x31 Bluetooth controls and motion detected.')
        elif self.motion is not None:
            say('DualSense | Live 0x31 Bluetooth controls detected. Motion off.')
        self.begin()
        self.buttons.take()

    def drain(self):
        if self.motion is None:
            return super().drain()
        count=0
        for _ in range(128):
            try:
                data=os.read(self.fd,512)
            except BlockingIOError:
                return count
            need(data,'DualSense Bluetooth input stream closed.')
            # A few queued basic-mode frames can predate the feature read.
            # A return to basic mode during use is a controller fault.
            if data[0]==1 and self.axes is None and not self.polling:
                continue
            need(len(data)==DS_BT_LEN and data[0]==DS_BT_ID,
                 'Lost full DualSense Bluetooth input (0x31). Reconnect and use --pad-check.')
            need(valid_crc(data,0xa1),'Invalid DualSense input CRC. Stopping.')
            if data[10]&2:
                need(self.polling,'Release R1 before starting.')
                raise Stop('R1')
            if not self.motion.feed(data,time.monotonic()):
                continue  # duplicate timestamp, never a new drive command
            count+=1
            # Keep taps between consecutive 40 Hz polls. Circle, Cross, L1.
            for code,bit in zip(self.buttons.codes,(data[9]&64,data[9]&32,data[10]&1)):
                self.buttons.edge(code,bool(bit))
            self.axes=tuple(axis(v,0.,mid,255.) for v,mid in zip(data[2:5],self.centers))
        raise ValueError('DualSense report queue overloaded.')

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
        axes=(state.lx,state.ly,state.rx) if hip else self.axes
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
        self.imu=None
        self.peak=0.

    def write(self,counts):
        if self.bus is None:
            return
        start=time.monotonic()
        self._write(counts)
        self.peak=max(self.peak,time.monotonic()-start)
        if self.imu is not None:
            self.imu.service('PWM end')

    def _write(self,counts):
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
            if self.imu is not None:
                self.imu.service('PWM preparation')
                # No stance to preserve before the first command. Do not
                # start the robot if the pre-write sample failed.
                if not self.started and self.imu.failure is not None:
                    raise self.imu.failure
            self.started=True
            for a,r,b in dirty:
                self.bus.send(a,r,b)
            # Preserve the contiguous knee/ankle/hip write sequence. All
            # modified blocks still get a full readback before the next frame.
            if self.imu is not None:
                self.imu.service('PWM writes')
            for b in dirty:
                self.check(b)
                if self.imu is not None:
                    self.imu.service('PWM readback')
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


def start_power(pad,bus,walker=None,heading=None):
    # The explicit --live launch arms the program. No button or stale stick
    # position is used as a startup command.
    hip=walker is None
    def poll():
        sample=pad.sample(hip)
        if walker is not None and heading is None and not pad.motion.fresh_report():
            return 'Waiting for fresh Bluetooth controls.'
        if heading is not None:
            # Always sample both, even when one axis is vertical.
            pad_yaw=pad.motion.heading()
            yaw=heading.update()
        if walker:
            walker.choose(sample.circles)
            walker.boost(sample.boosts)
        if heading is not None and (pad_yaw is None or yaw is None):
            return 'Aim the pad and robot across the floor with the chassis upright.'
        centered=abs(sample.command[0])<DEAD if hip else not any(sample.command)
        return None if centered else 'Center the drive sticks to start.'

    def wait_ready(powered):
        quiet=warned=None
        while True:
            reason=poll()
            if powered:
                bus.supply.beat()
            now=time.monotonic()
            if reason:
                quiet=None
                if warned!=reason:
                    say('WAIT |',reason)
                    warned=reason
            elif quiet is None:
                quiet=now
            elif now-quiet>=.15:
                return
            time.sleep(.012)

    # Only the unpowered setup can be retried. A gap invalidates that
    # entire run, including both yaw estimates and the neutral timer.
    for trial in range(1,ATTEMPTS+1):
        try:
            if heading is not None:
                heading.calibrate(pad)
            wait_ready(False)
            break
        except SampleGap as exc:
            if heading is None or trial==ATTEMPTS:
                raise
            say('SETUP |',exc,'Relays off. Rechecking both sensors. Keep still.')
    if bus is not None:
        bus.supply.enable(poll,time)
        # If posture changed while the relays settled, keep PWM off.
        if poll():
            wait_ready(True)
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


def drive(pad,bus,walker,route,heading):
    robot=walker.check.r
    out=Writer(bus,robot)
    slow=frames=0
    peak=pad_peak=plan_peak=0.
    parking=False
    capture=Capture()
    mode=DriveMode(body_only=heading is None)
    yaw=pad_yaw=None
    hold=False
    unsafe_tilt=False
    clear_since=None
    show_at=0.
    try:
        if mode.body_only:
            say('Step 20 v5 | BODY only. Up follows the nose. IMU heading and tilt checks off.')
        else:
            say('Step 20 v5 | Start in BODY. After READY tap L1 for PAD. Tap again for BODY.')
            say('PAD follows the USB-C edge. Align it with the nose and type zero at rest to realign.')
            say('Mode changes wait for centered sticks and touchdown. L1 alone never requests a step.')
        if walker.once:
            say('ONCE | Select speed in the first 0.20 s. Return to neutral before repeating.')
        say('Circle cycles WAVE -> RIPPLE -> TRIPOD. R1 or q then Enter cuts power.')
        say('X | +5% top speed per tap for all gaits. Restart resets to 100%.')
        say('Left stick moves. Right horizontal turns. Push farther for longer, faster steps.')
        if route:
            say('For a normal shutdown, center the sticks and type sit then Enter.')
            say('Use sit only on the tested surface with room to spread the feet and support to catch the body.')
        else:
            say('No matching Step 17 sitting record. Support the body before powering off.')
        start_power(pad,bus,walker,heading)
        if heading is not None:
            heading.tracking=True
            out.imu=heading
        # Same three populated PCA bursts as sit17. No interpolation from a guessed pose.
        out.write(walker.frame.counts)
        if bus is None:
            say('PRACTICE | Simulated stance. Keep sticks centered until READY.')
            if not mode.body_only:
                say('Turn the controller to test PAD. Positive yaw is left from above.')
        else:
            say('STAND | 18 calibrated centers requested. Keep drive sticks centered until READY.')
        settle=time.monotonic()+.9
        armed=False
        while True:
            start=time.monotonic()
            event=pad.sample()
            pad_peak=max(pad_peak,time.monotonic()-start)
            if bus is not None:
                bus.supply.beat()
            if not parking and not mode.body_only:
                try:
                    pad_yaw=pad.motion.heading()
                    yaw=heading.update()
                except power.pair.Stop:
                    # The relay stop handler raises a subclass of ValueError.
                    # SIGINT, SIGTERM and SIGHUP must always reach shutdown.
                    raise
                except (ValueError,TypeError,OSError,ArithmeticError) as exc:
                    # Retire both estimates together. Never rotate a held
                    # PAD command into BODY, or reuse a pending --once batch.
                    # Input validation, R1 and PWM remain outside this handler.
                    # A missing estimate cannot clear an existing chassis tilt hold.
                    unsafe_tilt=bus is not None and hold and yaw is None
                    heading.tracking=False
                    out.imu=None
                    pad.motion.disable()
                    mode.disable_heading()
                    yaw=pad_yaw=None
                    walker.field=False
                    walker.hold_heading()
                    capture=Capture()
                    hold=True
                    clear_since=None
                    if unsafe_tilt:
                        say('IMU FAULT |',exc,'| Chassis was too steep. Holding with power ON.')
                        say('Support the chassis before R1. Check its position before restarting.')
                    else:
                        say('IMU FAULT |',exc,'| BODY fallback.',
                            'Landing with power ON.' if bus is not None else 'Simulating landing.')
                        say('Center sticks until READY. Heading and tilt checks off. Restart to use PAD.')
            if not parking:
                # Stale controls never count as a centered stick. Preserve
                # the independent 200 ms Bluetooth shutdown in Radio.get().
                stale=mode.body_only and not pad.motion.fresh_report()
                if stale or (not mode.body_only and (pad_yaw is None or yaw is None)):
                    clear_since=None
                    if not hold:
                        hold=True
                        capture=Capture()
                        walker.hold_heading()
                        mode.pending=False
                        if stale:
                            say('HOLD | Waiting for fresh Bluetooth controls and centered sticks.')
                        else:
                            which='controller' if pad_yaw is None else 'robot'
                            say('HOLD |',which,'too steep. Restore direction and center the sticks.')
                elif hold and not unsafe_tilt:
                    if any(event.command) or walker.active:
                        clear_since=None
                    elif clear_since is None:
                        clear_since=start
                    elif start-clear_since>=.15:
                        hold=False
                        if mode.body_only:
                            if armed:
                                say('READY | BODY only | Stick up follows the nose. Move a stick to walk.')
                        else:
                            say('Heading restored |', 'PAD' if mode.field else 'BODY')
            plan_start=time.monotonic()
            if not parking and not hold:
                walker.boost(event.boosts)
            if not armed:
                if not hold:
                    walker.choose(event.circles)
                if not hold and start>=settle and not any(event.command):
                    armed=True
                    say('READY | BODY only | Up follows the nose |' if mode.body_only else
                        'READY | BODY | Tap L1 for PAD |',walker.gait.upper(),'|',
                        'push either drive stick for one complete cycle' if walker.once else 'center the sticks to land and stand')
                out.write(None)
            else:
                if event.line==b'sit' and not parking and not unsafe_tilt:
                    if route and not any(event.command) and pad.motion.fresh_report():
                        say('LAND | Returning feet to their zero stance one at a time before sitting.')
                        parking=True
                        if heading is not None:
                            heading.tracking=False
                    else:
                        say('Sit needs centered drive axes and a matching saved sitting record.')
                cmd=ZERO
                if not parking and not hold:
                    rest=(not any(event.command) and not walker.active and
                          walker.batch is None and capture.started is None)
                    mode.update(event.toggles,rest)
                    if event.line==b'zero':
                        mode.recenter(yaw,pad_yaw,rest)
                    walker.field=mode.field
                    cmd=event.command
                    if (walker.once and not walker.wait_neutral and
                            not walker.pause and walker.batch is None):
                        cmd=capture.take(cmd,start)
                    cmd=mode.resolve(cmd,yaw,pad_yaw)
                    if bus is None and (start>=show_at or event.toggles):
                        mode.display(mode.resolve(event.command,yaw,pad_yaw),yaw,pad_yaw)
                        show_at=start+.25
                frame=walker.step(cmd,0 if hold else event.circles,parking)
                plan_peak=max(plan_peak,time.monotonic()-plan_start)
                if out.imu is not None:
                    out.imu.service('gait planning')
                if walker.state=='PARKED':
                    need(walker.frame.counts==robot.zero or bus is None,'Home angles do not match.')
                    descend(pad,bus,out,route)
                    return
                out.write(None if frame is None else frame.counts)
            cost=time.monotonic()-start
            peak=max(peak,cost)
            frames+=1
            slow+=int(cost>=DT)
            if out.imu is not None:
                out.imu.wait(start+DT)
            else:
                time.sleep(max(0.,start+DT-time.monotonic()))
    finally:
        shutdown(bus,out)
        say('Ended | {} polls | {} at or above {:.0f} ms | peak {:.1f} ms'.format(
            frames,slow,DT*1000.,peak*1000.))
        if heading is not None:
            say('IMU | Calibration to fresh samples {:.1f} ms | longest interval within a stream {:.1f} ms.'.format(
                1000.*heading.handoff,1000.*heading.peak))
        say('TIMING | peaks in ms | controller {:.1f} | gait {:.1f} | PWM {:.1f} | IMU read {:.1f}'.format(
            1000.*pad_peak,1000.*plan_peak,1000.*out.peak,1000.*heading.max_read if heading is not None else 0.))
        if heading is not None:
            say('TRACKING | {} extra IMU readings | longest gap {:.1f} ms at {}'.format(
                heading.extra,1000.*heading.max_gap,heading.slowest))
        say('Swing samples slowed for joint travel |',walker.extra,
            '| groups needing extra time',walker.overruns)
        say('Completed cycles |','  '.join('{} {}'.format(g,walker.cycles[g]) for g in GAITS))
        say('Minimum modeled support {:.1f} mm | {}'.format(
            walker.check.min_margin,walker.check.guard.report()))


def check_pad(args):
    """Check actual motion, controls and yaw without opening any robot hardware."""
    with sit.session() as terminal, ExitStack() as stack:
        say('PAD CHECK | No robot IMU, relay or PWM access. Keep the pad still. Tilt is OK.')
        pad=Radio(stack,args.device,terminal)
        while True:
            pad.motion.begin_bias()
            started=time.monotonic()
            while time.monotonic()-started<DURATION:
                pad.sample()
                pad.motion.check()
                time.sleep(.012)
            try:
                if pad.motion.finish_bias():
                    break
            except ValueError as exc:
                if not str(exc).startswith('Keep the DualSense'):
                    raise
                say('WAIT |',exc)
        say('READY | Turn the USB-C edge left by 90 deg. Expect +90. Right is negative.')
        say('Tap L1 to check the button. R1 or q then Enter exits.')
        due=0.
        while True:
            event=pad.sample()
            yaw=pad.motion.heading()
            if event.toggles:
                say('L1 pressed.')
            if time.monotonic()>=due:
                if yaw is None:
                    say('Near vertical. Aim the USB-C edge across the floor.')
                else:
                    say('Controller yaw {:+6.1f} deg'.format(deg(yaw)))
                due=time.monotonic()+.25
            time.sleep(.012)


def run(args):
    cal.validate_modules()
    if args.pad_check:
        return check_pad(args)
    if args.hip_check:
        data=cal.read(args.live)
        sit.complete(data)
        say('Step 20 | RM.h direction and scale | +{} ticks from {}'.format(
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
            # In practice the IMU alone uses the bus. Leave the actuator
            # bus argument disconnected from every power and output path.
            use_imu=not (args.hip_check or args.body_only)
            shared=stack.enter_context(c.hardware()) if args.live or use_imu else None
            bus=shared if args.live else None
            if args.live:
                stack.enter_context(powered(bus,(0x41,) if args.hip_check else c.BOARDS))
                need(cal.read(True)==data,'Pinout changed while opening the session.')
                if not args.hip_check:
                    need(Robot(args,True).signature()==robot.signature(),'Calibration changed at startup.')
            heading=Heading(stack,shared,args) if use_imu else None
            pad=Radio(stack,args.device,fd,args.hip_check,args.body_only)
            if args.hip_check:
                hip_check(pad,bus,data)
            else:
                drive(pad,bus,walker,route,heading)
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
    mode.add_argument('--pad-check',action='store_true',help='Bluetooth motion check only, no robot hardware')
    mode.add_argument('--live',action='store_true',help='Start powered operation on neutral')
    mode.add_argument('--practice',action='store_true',help='Use Bluetooth and IMU without GPIO or servo outputs')
    parser.add_argument('--address',type=lambda x:int(x,0),choices=(0x68,0x69),default=0x68,metavar='0x68|0x69',
                        help='IMU I2C address on bus 1, default 0x68')
    parser.add_argument('--wake',action='store_true',help='Temporarily wake a sleeping IMU (restores sleep on exit)')
    parser.add_argument('--body-only',action='store_true',
                        help='Skip both IMUs. Robot-centric walking only. No L1 or tilt checks.')
    parser.add_argument('--hip-check',action='store_true',help='Only measure the right middle hip')
    parser.add_argument('--once',action='store_true',help='One full gait cycle per stick excursion')
    parser.add_argument('--gait',choices=GAITS,default='wave',help='Initial gait')
    parser.add_argument('--device',default='auto',help='Bluetooth event node')
    parser.add_argument('--knee',help='If needed, choose a saved Step 17 knee reference')
    parser.add_argument('--ankle',help='If needed, choose a saved Step 17 ankle reference')
    args=parser.parse_args(argv)
    if args.body_only and (not (args.practice or args.live) or args.hip_check or args.wake):
        parser.error('Use --body-only with --practice or --live, without --hip-check or --wake.')
    if args.pad_check and (args.once or args.hip_check or args.wake):
        parser.error('Use --pad-check alone or with --device.')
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
