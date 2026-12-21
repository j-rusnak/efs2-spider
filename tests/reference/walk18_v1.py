# Offline regression reference. Do not deploy to the robot.
if __name__ == "__main__":
    raise SystemExit("Test fixture. Run tests/run.py from the repository root.")

#!/usr/bin/env python3
"""Spider Robot / Step 18. Body-relative walking on level ground. Python 3.6+.

Run alongside sit17.py v4 and the installed Step 13-16 modules.
  python3 walk18.py --hip-check --live   measure RM.h only, with legs unloaded
  python3 walk18.py                      simulate one full cycle in every gait
  python3 walk18.py --practice           Bluetooth, no I2C, GPIO or servo power
  python3 walk18.py --live               stand at the 18 centers, then walk
  python3 walk18.py --live --once        one cycle per stick excursion

--live starts movement as soon as the mapped Bluetooth pad is neutral and
the relays have settled. Keep clear before launching. Start belly down with
hips aligned and the legs in the tested sitting pose. Use a support that can
catch the body and a physical power cutoff. R1, q then Enter, Ctrl+C or
controller loss cuts power and can drop the robot. No automatic rearming.

Left stick translates relative to the front. Right horizontal turns.
Circle selects Wave -> Ripple -> Tripod -> Wave after touchdown.
Center the drive axes to land and stand. In --once, move a drive stick
at least halfway. The entire selected cycle runs at test stride. Recenter
before starting another cycle. All other buttons and right Y are unused.
If a matching Step 17 record is loaded, typing sit then Enter at rest requests
the saved descent after stepping home. Only use on the tested surface.
No IMU heading, attitude correction or contact estimation.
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
    from direction import advance, anchor, sticks
    from gait import schedule
    from statics import support
    import workspace
except ImportError as exc:
    sys.exit('Install in ~/spider_robot/step13 with Step 17 v4. '+str(exc))

GAITS = ('wave','ripple','tripod')
HOME = home_targets()
RADIUS = max(math.hypot(x,y) for x,y,z in HOME.values())
HIP = Path(__file__).resolve().with_name('hip18.json')
TEST_JOINT = 'RM.h'
SAMPLE = 12
DEAD = .14
DT = .025                   # target 40 command updates/s, PCA still nominally 50 Hz
SLOT = 40                   # one second per group, including all-feet-down time
LIFT = 12.                  # mm, matches the Step 13 preview
STRIDE = 18.                # mm of chassis travel per full cycle at full stick
TURN = rad(4.)              # radians per cycle at full turn
FRAME = namedtuple('Frame','counts margin gap q actual')
Input = namedtuple('Input','command circles line')
START = 'python3 walk18.py --hip-check --live'


class Stop(Exception):
    """Operator requested an immediate cut."""


def command(lx,ly,rx):
    # The saved pad map has positive raw Y down and positive raw X right.
    # Bound the combined displacement at the most distant nominal foot.
    x,y,w = sticks(lx,ly,rx,STRIDE,TURN,DEAD)
    factor = max(1.,(math.hypot(x,y)+RADIUS*abs(w))/STRIDE)
    return x/factor,y/factor,w/factor


def full_cycle_request(cmd):
    # Avoid capturing a barely perceptible first input as the whole stride.
    # Choose a deliberate excursion, then preserve the translation/yaw ratio.
    x,y,w=cmd
    amount=max(math.hypot(x,y)/STRIDE,abs(w)/TURN)
    if amount < (.5-DEAD)/(1.-DEAD):
        return ZERO
    divisor=max(amount,(math.hypot(x,y)+RADIUS*abs(w))/STRIDE)
    return x/divisor,y/divisor,w/divisor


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
    # Verify that even a full lateral shift by one stride can be encoded.
    # A near-zero displacement here usually means the wrong pivot was tracked.
    hi=math.floor(sit.PULSE_US[1]*min(sit.OSC_MHZ)/(c.P+1))
    lo=math.ceil(sit.PULSE_US[0]*max(sit.OSC_MHZ)/(c.P+1))
    span=abs(slope)*deg(math.atan2(STRIDE,G.L0+G.L1))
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

    def frame(self,feet,air):
        solved=solve_body_targets(feet)
        q={(l,j):v for l in LEGS for j,v in zip(workspace.JOINTS,solved[l])}
        return self.evaluate(q,air)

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
        self.pose=ZERO
        self.recent=[]
        self.state='STAND'
        self.frame=self.check.frame(self.feet,())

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
        self.pose=ZERO
        self.air=self.group
        self.frozen=False
        self.duration=round(SLOT*n*self.timing.width) if not home_leg else round(.9*SLOT)
        if home_leg:
            target=ZERO
        elif self.once:
            # Remaining fraction in body coordinates (constant SE(2) twist).
            target=advance(ZERO,self.batch,1.-self.completed/n)
        else:
            target=advance(ZERO,cmd,1.-self.timing.beta/2.)
        self.end={l:anchor(target,HOME[l]) for l in self.group}

    def finish(self):
        self.active=False
        self.air=()
        self.pause=SLOT-self.duration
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
            self.say('CYCLE |',self.gait.upper(),self.cycles[self.gait],'| all six targets down')
            if self.once:
                self.batch=None
                self.wait_neutral=True
                need(all(distance(self.feet[l],HOME[l])<1.e-6 for l in LEGS),
                     'Single cycle failed to close.')
        if self.batch is None:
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
                home_leg=next((l for l in LEGS if distance(self.feet[l],HOME[l])>1.e-6),None)
                if home_leg is None:
                    self.state='PARKED'
                    return None
            elif self.wait_neutral:
                if not any(cmd):
                    self.wait_neutral=False
                    self.say('READY |',self.gait.upper(),'| move a drive stick halfway for another cycle.')
                self.state='STAND'
                return None
            elif self.batch is None:
                if not any(cmd):
                    if self.state!='STAND':
                        self.say('STAND | all feet down. Holding current stance.')
                    self.state='STAND'
                    return None
                if self.once:
                    cmd=full_cycle_request(cmd)
                    if not any(cmd):
                        return None
                    self.batch=cmd
                    self.completed=0
                if self.state=='STAND':
                    self.say('WALK |',self.gait.upper())
            self.start(self.batch or cmd,home_leg)
        if self.batch is not None:
            cmd=self.batch
        if not any(cmd):
            self.frozen=True
        self.state='HOME' if self.home_leg else ('LAND' if self.frozen else 'WALK')
        u0=self.tick/self.duration
        self.tick+=1
        u=self.tick/self.duration
        if not self.frozen:
            # Changes in direction take effect during the current step.
            # Freeze body travel immediately on neutral. Never skip a sample.
            ds=(smooth(u)-smooth(u0))/len(self.timing.groups)
            candidate=advance(self.pose,cmd,ds)
            # A foot can wait longer than one cycle after repeated gait
            # changes. Let the next group catch up instead of dragging it.
            if all(distance(local(candidate,self.origin[l]),HOME[l])<=2.*STRIDE
                   for l in LEGS if l not in self.group):
                self.pose=candidate
        for l in LEGS:
            p=self.origin[l]
            if l in self.group:
                p=swing(p,self.end[l],u,LIFT)
            self.feet[l]=local(self.pose,p)
        self.frame=self.check.frame(self.feet,self.group)
        if self.tick==self.duration:
            self.finish()
        return self.frame


def distance(a,b):
    return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))


def preview(robot):
    for gait in GAITS:
        check=Check(robot)
        sim=Walker(check,gait,True,lambda *a:None)
        seen=set()
        peak={l:0. for l in LEGS}
        count=0
        while not sim.cycles[gait]:
            sim.step(command(0.,-1.,0.))
            count+=1
            seen.update(sim.air)
            for l,p in sim.feet.items():
                peak[l]=max(peak[l],p[2]-HOME[l][2])
            need(count<=SLOT*len(sim.timing.groups),'Cycle did not finish.')
        need(seen==set(LEGS) and min(peak.values())>LIFT-.01 and
             (not robot.hip or sim.frame.counts==robot.zero),'Incomplete gait preview.')
        say('{:7} | {} | {:.1f} s | all 6 lifted {:.1f} mm | model support {:.1f} mm | '
            'gap bound {:.1f} mm | peak hip {:.2f} deg | returned to zero'.format(
                gait.upper(),'  '.join('+'.join(g) for g in sim.timing.groups),
                SLOT*DT*len(sim.timing.groups),min(peak.values()),check.min_margin,
                check.guard.minimum.reserve,check.max_h))


class Buttons:
    """Observe individual EV_KEY events in the existing evdev reader's one drain."""
    def __init__(self,dev,ec,code):
        self.dev,self.ec,self.code=dev,ec,code
        self.down=False
        self.presses=0

    def edge(self,down):
        if down and not self.down:
            self.presses+=1
        self.down=down

    def read(self):
        for event in self.dev.read():
            if event.type==self.ec.EV_KEY and event.code==self.code and event.value in (0,1):
                self.edge(event.value==1)
            yield event

    def active_keys(self):
        keys=self.dev.active_keys()
        self.edge(self.code in keys)
        return keys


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
             keys['Circle']==306 and keys['R1']==309 and keys['L1']==308,
             'Check the measured DualSense mapping with wireless13.py --check.')
        self._dev,self._ec,self.terminal=dev,ec,terminal
        self._stops={keys['R1']}
        self.buttons=Buttons(dev,ec,keys['Circle'])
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
        self.buttons.presses=0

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
        clicks=self.buttons.presses
        self.buttons.presses=0
        axes=state.lx,state.ly,state.rx
        need(all(math.isfinite(n) and -1.<=n<=1. for n in axes),'Invalid drive axis.')
        return Input((state.lx,0.,0.) if hip else command(*axes),clicks,line)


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
                    need(abs(n-self.ticks[j])<=math.ceil(abs(self.plan.slope[j])*3.),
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


def start_power(pad,bus,walker=None):
    # The explicit --live launch arms the program. No button or stale stick
    # position is used as a startup command.
    hip=walker is None
    quiet=None
    warned=False
    while True:
        sample=pad.sample(hip)
        if walker:
            walker.choose(sample.circles)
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
        def poll():
            sample=pad.sample(hip)
            if walker:
                walker.choose(sample.circles)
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


def drive(pad,bus,walker,route):
    robot=walker.check.r
    out=Writer(bus,robot)
    slow=frames=0
    peak=0.
    parking=False
    try:
        say('Circle cycles WAVE -> RIPPLE -> TRIPOD. R1 or q then Enter cuts power.')
        say('Left stick moves. Right horizontal turns. All other buttons and right vertical ignored.')
        if route:
            say('For a normal shutdown, center the sticks and type sit then Enter.')
            say('Use sit only on the tested surface with room to spread the feet and support to catch the body.')
        else:
            say('No matching Step 17 sitting record. Support the body before powering off.')
        start_power(pad,bus,walker)
        # Same three populated PCA bursts as sit17. No interpolation from a guessed pose.
        out.write(walker.frame.counts)
        say('STAND | 18 calibrated centers requested. Keep drive sticks centered until READY.')
        settle=time.monotonic()+.9
        armed=False
        while True:
            start=time.monotonic()
            event=pad.sample()
            if bus is not None:
                bus.supply.beat()
            if not armed:
                walker.choose(event.circles)
                if start>=settle and not any(event.command):
                    armed=True
                    say('READY |',walker.gait.upper(),'|',
                        'move a drive stick halfway for one complete cycle' if walker.once else 'center the sticks to land and stand')
                out.write(None)
            else:
                if event.line==b'sit' and not parking:
                    if route and not any(event.command):
                        say('LAND | Returning feet to their zero stance one at a time before sitting.')
                        parking=True
                    else:
                        say('Sit needs centered drive axes and a matching saved sitting record.')
                frame=walker.step(event.command,event.circles,parking)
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
            say('OFFLINE | No controller, relays or PWM. Full forward cycle in each gait.')
            preview(robot)
            return
        route=lowering_route(robot)
        walker=Walker(Check(robot),args.gait,args.once)
    say('LIVE | Keep clear. Stand will start on neutral.' if args.live and not args.hip_check else
        'LIVE | RM hip only. Keep clear.' if args.live else 'PRACTICE | No relays or PWM.')
    with sit.session() as fd:
        with ExitStack() as stack:
            bus=None
            if args.live:
                bus=stack.enter_context(c.hardware())
                stack.enter_context(powered(bus,(0x41,) if args.hip_check else c.BOARDS))
                need(cal.read(True)==data,'Pinout changed while opening the session.')
                if not args.hip_check:
                    need(Robot(args,True).signature()==robot.signature(),'Calibration changed at startup.')
            pad=Radio(stack,args.device,fd)
            if args.hip_check:
                hip_check(pad,bus,data)
            else:
                drive(pad,bus,walker,route)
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
    parser.add_argument('--hip-check',action='store_true',help='Only measure the right middle hip')
    parser.add_argument('--once',action='store_true',help='One full gait cycle per stick excursion')
    parser.add_argument('--gait',choices=GAITS,default='wave',help='Initial gait')
    parser.add_argument('--device',default='auto',help='Bluetooth event node')
    parser.add_argument('--knee',help='If needed, choose a saved Step 17 knee reference')
    parser.add_argument('--ankle',help='If needed, choose a saved Step 17 ankle reference')
    args=parser.parse_args(argv)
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
