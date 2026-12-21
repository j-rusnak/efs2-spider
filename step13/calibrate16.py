#!/usr/bin/env python3
"""Spider Robot • Step 16 v3 • sequential manual center calibration, Python 3.6+.

Install beside the Step 15 files. Uses the measured Bluetooth DualSense map.
  python3 calibrate16.py                         show saved centers, no devices
  python3 calibrate16.py --check-pad             test steady Bluetooth input with all controls released
  python3 calibrate16.py --practice RM.k         single dry run with the real pad
  python3 calibrate16.py --practice              rehearse pending joints, no outputs
  python3 calibrate16.py --live                  resume all unsaved centers
  python3 calibrate16.py --live RM.k             revisit a specific joint
  python3 calibrate16.py --live RM.k RM.a RM.h   a chosen sequence
  python3 calibrate16.py --live RM.k --at N      verified start for this joint only

Every hip, knee and ankle trims by one tick without a preset center window.
Each live trim needs a separate arm confirmation, neutral controls and fresh L1.
Keep L1 held while inspecting. No X taps or hold timeout. Fresh reports must
continue. Release L1 immediately if there is binding, buzzing or heating.
This tool records drawing zero. It cannot measure shaft angle, find end stops,
check other leg positions, or measure relay voltage. Never use it to sweep.
Support the body AND links. Keep a physical cutoff within reach. Stop other
servo programs. Check the two relay feeds independently before live use.
"""
import argparse
from contextlib import ExitStack, contextmanager
import copy
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import stat
import time
import sys
import tempfile
import termios

try:
    import center14 as c
    import zero14 as z
    import servo_power14 as power
    import sequence14 as seq
except ImportError as exc:
    sys.exit('Use this file in ~/spider_robot/step13 with the Step 15 update. ' + str(exc))


ORDER = tuple(leg+'.'+joint for leg in ('RM','LM','RF','LF','RR','LR') for joint in 'kah')
FLAGS = {0x40:24, 0x41:11}
WORDS = {'k':'Knee', 'a':'Ankle', 'h':'Hip'}
YAW = {'LF':45, 'LM':90, 'LR':135, 'RF':-45, 'RM':-90, 'RR':-135}

# ON is programmed at 0. OFF must be distinct and fit the PCA9685's 12-bit
# counter. Bits above it include the FULL_OFF flag. Never truncate or wrap.
LAST_COUNT=(1 << 12)-1


def pulse_count(n):
    return type(n) is int and 1<=n<=LAST_COUNT


def starting_count(joint,data,at):
    """Keep Step 16 independent of the older single-joint trim window."""
    saved=data['joints'][joint]['zero_ticks']
    if at is not None:
        first,source=at,'operator-specified start'
    elif saved is not None:
        first,source=saved,'saved zero for this joint'
    else:
        first,source=c.NEUTRAL,'nominal 1500 us estimate, unmeasured'
    c.need(pulse_count(first),joint+' requires a nonzero 12-bit PWM count.')
    return first,source


def validate_modules():
    c.need(tuple(seq.plan(())) == ORDER and tuple(z.ORDER) == ORDER and c.P == 121
           and c.NEUTRAL == 307,
           'Unexpected sequence, nominal center or prescale. Check your Step 15 files.')
    c.need(c.power is power and z.c is c and power.RELAY == FLAGS and
           power.PINS == power.pair.PINS == (11,24) and power.BOARDS == power.pair.PCAS == c.BOARDS,
           'Relay assignment mismatch. No output allowed.')
    c.need(hasattr(z.BluetoothPad,'begin') and hasattr(z.BluetoothPad,'probe') and z.REPORT_GAP==.20 and hasattr(power,'Supply'),
           'Install the Step 15 update first.')


def report_node(bt, node, dev):
    """Find the matching Bluetooth HID ancestor, including older sysfs layouts."""
    event=bt.INPUT / os.path.basename(node)
    parent=(event/'device').resolve(strict=True)
    # Check the event node has not been reassigned since opening evdev.
    major,minor=map(int,(event/'dev').read_text().strip().split(':'))
    c.need(os.fstat(dev.fd).st_rdev==os.makedev(major,minor),'Controller changed. Start again.')
    lineage=(parent,)+tuple(parent.parents)
    roots=[p for p in lineage if p.name.startswith('0005:')]
    c.need(len(roots)<=1,'Ambiguous Bluetooth HID parent.')
    uniq=bt.unit(node,dev)
    choices=[]
    for entry in bt.HIDRAW.glob('hidraw[0-9]*'):
        if not re.fullmatch(r'hidraw[0-9]+',entry.name):
            continue
        try:
            root=(entry/'device').resolve(strict=True)
            if not root.name.startswith('0005:'):
                continue
            if roots:
                if root!=roots[0]:
                    continue
            else:
                # Some virtual input layouts expose only the identity string.
                attrs=dict(row.split('=',1) for row in (root/'uevent').read_text().splitlines()
                           if '=' in row)
                same=attrs.get('HID_UNIQ','').strip().lower()
                expected='0005:{:08X}:{:08X}'.format(dev.info.vendor,dev.info.product)
                if not uniq or same!=uniq or attrs.get('HID_ID','').upper()!=expected:
                    continue
            ma,mi=map(int,(entry/'dev').read_text().strip().split(':'))
            choices.append(('/dev/'+entry.name,os.makedev(ma,mi)))
        except FileNotFoundError:
            continue
    c.need(len(choices)==1,'Expected one matching Bluetooth hidraw endpoint, found {}. '
           'Leave servo power off. Check the Bluetooth connection and /sys/class/hidraw.'.format(len(choices)))
    return choices[0]


def open_reports(stack, bt, node, dev):
    """Open only the mapped pad. Never change permissions from the calibration program."""
    path,device=report_node(bt,node,dev)
    info=os.lstat(path)
    c.need(stat.S_ISCHR(info.st_mode) and info.st_rdev==device,
           'Unexpected HID node. Reconnect and run --check-pad.')
    try:
        raw=os.open(path,os.O_RDONLY|os.O_NONBLOCK|os.O_NOFOLLOW)
    except PermissionError:
        c.say('The mapped controller needs read access to',path,'for continuous reports.')
        c.say('Keep servo power off. Use the following command for this connected pad only.')
        if not shutil.which('setfacl'):
            c.say('If setfacl is missing, install the acl utilities first with sudo apt-get install acl')
        c.say('sudo setfacl -m u:{}:r-- {}'.format(os.getuid(),path))
        c.say('Then rerun python3 calibrate16.py --check-pad as your normal user.')
        raise ValueError('Controller report access denied. No automatic permission changes.')
    stack.callback(os.close,raw)
    st=os.fstat(raw)
    c.need(stat.S_ISCHR(st.st_mode) and st.st_rdev==device and
           report_node(bt,node,dev)==(path,device),'HID device changed during setup.')
    c.say('Bluetooth input reports from',path)
    return raw


class InspectionPad(z.BluetoothPad):
    """Use the Step 14 event reader and setup resync. Require a real report stream.

    evdev alone can retain an old key state. An unchanged L1 is allowed for as
    long as the matched pad supplies fresh reports. No fallback to a tap timer.
    """
    def __init__(self,stack,device):
        import wireless13 as bt
        node,dev,ec=bt.find_pad(stack,device)
        self.reader=bt.reader(node,dev,ec)
        self.reader.latch_pose=True
        self.profile=p=self.reader.profile
        c.need(dev.info.bustype==p['device']['ids'][0]==bt.BT and p['axes']==[0,1,2,5]
               and p['signs']==[1,1,1,1] and
               all(p['buttons'][b]==v for b,v in [('Circle',306),('X',305),('L1',308),('R1',309)]),
               'Check the saved DualSense map with wireless13.py --check.')
        self.raw_keys=set()
        self.last_state=self.last_change=self.last_report=None
        self.polling=False
        self._dev,self._ec=dev,ec
        self._stops={p['buttons']['Circle'],p['buttons']['R1']}
        self.fd=open_reports(stack,bt,node,dev)
        self.probe()
        c.need(self.fd is not None,'No continuous reports at rest. Leave servo power off and reconnect the pad.')
        c.say('INSPECTION MODE | No X taps. No time limit while holding L1 with live reports.')

    def get(self):
        c.need(self.fd is not None,'Report stream missing. No resume.')
        return super().get()


def check_pad(device):
    """Test a stationary controller for longer than the old activity window."""
    c.say('Leave all controls released for 4 seconds. Bluetooth only. No GPIO, I2C or PWM.')
    with ExitStack() as stack:
        pad=InspectionPad(stack,device)
        pad.begin()
        start=time.monotonic()
        while time.monotonic()-start < 3.:
            state=pad.get()
            c.need(not pad.raw_keys and not any(state[4:]) and max(map(abs,state[:4]))<.15,
                   'Release every control while testing the idle link.')
            time.sleep(.015)
    c.say('PASS | Fresh idle Bluetooth reports. No tap required. No servo outputs.')


def inspection_loop(pad,out):
    """Step 16 alone has no powered hold duration cap. All deadlines use real elapsed time."""
    unit=getattr(out.bus,'supply',None)
    key=pad.profile['buttons']['L1']
    ready=False
    neutral=last_step=previous=None
    center=True
    waiting=time.monotonic()
    c.say('Center both sticks and release all buttons. Hold L1 only after READY.')
    while True:
        started=time.monotonic()
        c.need(previous is None or started-previous<=.040,'Controller poll gap exceeded 40 ms.')
        previous=started
        state=pad.get()
        now=time.monotonic()
        c.need(now-started<=.020,'Slow controller read.')
        c.need(not state.stop,'Circle stop. No center saved.')
        c.need(not state.pose,'R1 stop. No center saved.')
        if last_step is None:
            c.need(now-waiting<45.,'Timed out before enabling. No output.')
            quiet=max(map(abs,state[:4]))<.15 and pad.raw_keys==({key} if state.hold else set())
            if not quiet or (state.hold and not ready):
                ready,neutral=False,None
            elif not state.hold:
                if neutral is None:
                    neutral=now
                elif not ready and now-neutral>=.35:
                    c.say('READY. Hold L1 alone with sticks centered.')
                    ready=True
            else:
                if unit is not None:
                    c.verify(out.bus,report=False)
                    def check_hold():
                        s=pad.get()
                        c.need(s.hold and not s.stop and not s.pose and pad.raw_keys=={key}
                               and max(map(abs,s[:4]))<.15,'Controls changed during relay start.')
                    unit.enable(check_hold,time)
                    unit.check(out.a)
                    previous=started=now=time.monotonic()
                out.set(out.first)
                last_step=now
                c.say('Holding',out.first,'ticks. Keep L1 held to inspect. Release L1 to finish.')
        elif not state.hold:
            return out.previous
        else:
            # Each get() has verified recent radio activity before renewing power.
            if unit is not None:
                unit.beat()
            out.audit()
            c.need(time.monotonic()-started<=.020,'Slow I2C audit.')
            if abs(state.lx)<.18:
                center=True
            elif center and abs(state.lx)>=.65:
                center=False
                if now-last_step>=.35:
                    new=out.previous+(1 if state.lx>0 else -1)
                    if pulse_count(new):
                        out.set(new)
                        last_step=now
                        c.say('Ticks',new)
                    else:
                        c.say('Cannot encode that pulse on the PCA9685. Count unchanged.')
        elapsed=time.monotonic()-started
        c.need(elapsed<.040,'Session delay exceeded 40 ms.')
        time.sleep(max(0.,.015-elapsed))


def read(live):
    if not os.path.lexists(str(c.MAP)):
        c.need(not live, 'No pinout14.json. With both rails verified off use center14.py prepare --relays-off.')
        return c.validate(c.blank())
    c.need(c.MAP.is_file() and not c.MAP.is_symlink(), 'Expected a regular pinout14.json.')
    return c.read_map()


def remaining(data):
    return [j for j in ORDER if data['joints'][j]['zero_ticks'] is None]


def status(data):
    print('Drawing zeros in PCA ticks. Dash means unrecorded. PRE_SCALE 121.')
    print('Leg      knee     ankle      hip')
    for leg in ('RM','LM','RF','LF','RR','LR'):
        values = [data['joints'][leg+'.'+axis]['zero_ticks'] for axis in 'kah']
        print('{:3} {:>9} {:>9} {:>8}'.format(leg, *(str(x) if x is not None else '-' for x in values)))
    left = remaining(data)
    c.say('Saved {}/18.'.format(18-len(left)), 'Next '+left[0] if left else
          'Centers complete. Directions, angle scales and travel still need separate validation.')


def prompt(fd, message):
    # A leftover line or pasted command must never arm a later joint or commit a zero.
    termios.tcflush(fd,termios.TCIFLUSH)
    return input(message+' > ').strip()


def confirm_setup(fd):
    c.say('LIVE • Support the chassis AND limbs independently. Keep hands clear and a physical cutoff ready.')
    c.say('Both GPIOs are commanded LOW. Software cannot measure the two servo rails.')
    c.say('Confirm the supply is suitable, both rails are off, and each relay was tested separately.')
    c.say('BOARD 24 must power ONLY 0x40. BOARD 11 must power ONLY 0x41. Other rail must stay at 0 V.')
    c.say('If V+ is tied, either test is missing, or a relay sticks, quit now. See RELAYS14.md.')
    c.need(prompt(fd,'If all of that is confirmed type separate, otherwise Enter to quit')=='separate',
           'Stopped before any relay enable.')


def backup(data):
    """One private recovery copy before the first explicit save of this run."""
    payload=c.MAP.read_bytes()
    c.need(json.loads(payload.decode('utf8'),object_pairs_hook=c.unique)==data,
           'Pinout changed before backup. No save.')
    fd,name=tempfile.mkstemp(dir=str(c.HERE),prefix='pinout14-before-center-',suffix='.json')
    with os.fdopen(fd,'wb') as f:
        f.write(payload)
        f.flush()
        os.fsync(f.fileno())
    c.need(Path(name).read_bytes()==payload,'Backup verification failed.')
    c.say('Original centers backed up in',Path(name).name)


def save(data,joint,tick,first_save):
    c.need(pulse_count(tick),'Invalid PWM count for saved center.')
    if first_save:
        backup(data)
    updated=copy.deepcopy(data)
    updated['joints'][joint].update(zero_ticks=tick,prescale=c.P)
    c.need(read(True)==data,'Pinout changed. Stopped without overwriting it.')
    c.write_map(updated)   # Step 14 uses a flushed temporary file and atomic replace.
    c.need(read(True)==updated,'Save verification failed. Check pinout14.json before proceeding.')
    c.say('SAVED',joint,tick,'ticks |',18-len(remaining(updated)),'of 18 recorded.')
    return updated


@contextmanager
def station(live,fd):
    """Keep both pins configured LOW between joints, including all blocking prompts."""
    if not live:
        yield None,None
        return
    with c.hardware() as bus:
        gpio=power.pair.driver()
        with power.pair.configured(gpio):
            c.verify(bus)
            confirm_setup(fd)
            yield bus,gpio
            c.verify(bus,report=False)


@contextmanager
def one_supply(bus,gpio,j):
    """Reuse Step 14's one-shot relay watchdog. A stopped supply cannot rearm."""
    if bus is None:
        yield
        return
    board=c.PINS[j][0]
    c.need(bus.supply is None,'Previous relay session still present.')
    unit=power.Supply(gpio,[board])
    c.need(unit.pins==(FLAGS[board],),'Wrong relay selected.')
    bus.supply=unit
    unit.worker.start()
    try:
        yield
    finally:
        try:
            unit.off()
        finally:
            unit.closing.set()
            unit.worker.join()
            bus.supply=None


class Output(c.Output):
    """Audit a byte of the current command as well as an unused channel each poll."""
    offset=0

    def __init__(self,bus,joint,first):
        c.need(pulse_count(first),'Invalid PWM starting count.')
        super().__init__(bus,joint,first,1,LAST_COUNT)

    def check_byte(self,i):
        expected=(0,0,self.previous & 255,self.previous >> 8)
        c.need(self.bus.read_byte_data(self.a,6+4*self.ch+i)==expected[i],
               'Target readback changed. Stop and check board power and other writers.')

    def audit(self):
        super().audit()
        if self.bus is not None:
            self.check_byte(self.offset)
            self.offset=(self.offset+1)%4

    def final_check(self):
        c.need(type(self.previous) is int,'No valid hold.')
        if self.bus is None:
            return
        for i in range(4):
            self.check_byte(i)
        for a,ch in self.other:
            c.need(self.bus.read_byte_data(a,9+4*ch)&16,'Another PWM channel was active at release.')
        for a in c.BOARDS:
            mode,m2,p=c.modes(self.bus,a)
            c.need((mode & 127,m2,p)==(32,4,c.P),'Board changed during trim.')


def trim(fd,bus,gpio,args,data,joint,first):
    # Open a fresh Bluetooth reader only AFTER the arm prompt. No event backlog
    # from long terminal pauses or the previous servo can advance this one.
    with ExitStack() as stack:
        pad=InspectionPad(stack,args.device)
        if bus is not None:
            c.need(read(True)==data,'Pinout changed. Cancelled before enable.')
            c.verify(bus,report=False)
        c.say('Wait for READY. Hold L1 alone until Holding. Verify the correct joint moves.')
        c.say('Left stick right/left or keyboard + or - then Enter. Recenter and wait 0.5 s per tick.')
        c.say('Release L1 to review. Circle, R1, q then Enter or Ctrl+C cancels. Stay with the joint throughout.')
        termios.tcflush(fd,termios.TCIFLUSH)
        pad.begin()
        out=Output(bus,joint,first)
        with one_supply(bus,gpio,joint):
            try:
                try:
                    final=inspection_loop(z.TerminalPad(pad,fd),out)
                finally:
                    # Drop both relays before any more I2C operations on every exit.
                    if bus is not None:
                        bus.supply.off()
                c.need(final==out.previous,'Final command changed.')
                out.final_check()
            finally:
                # Finish both shutdown attempts even if a second interrupt arrives.
                old=signal.pthread_sigmask(signal.SIG_BLOCK,power.pair.STOPS)
                try:
                    try:
                        if bus is not None:
                            bus.supply.off()
                    finally:
                        out.close()
                finally:
                    signal.pthread_sigmask(signal.SIG_SETMASK,old)
        if bus is not None:
            c.verify(bus,report=False)
            c.say('Both relays commanded LOW. 32/32 PWM outputs verified FULL_OFF.')
        return final


def show_joint(i,n,joint,first,source,data):
    leg,axis=joint.split('.')
    c.say('\n'+seq.label(i,n,joint),'| physical relay pin',FLAGS[c.PINS[joint][0]])
    c.say(WORDS[axis]+' drawing zero.',z.ZERO[axis])
    if axis=='h':
        c.say('Model mount heading {:+d} deg from body forward, positive toward the left.'.format(YAW[leg]))
        c.say('Align to the actual mount centerline. Do not seek travel limits.')
    old=data['joints'][joint]['zero_ticks']
    if old is not None:
        c.say('Existing saved zero',old,'ticks. Saving here replaces it.')
    c.say('Start',first,'ticks |',source,'| one tick per tap')
    c.say('The first pulse can move the joint. Verify support, starting pose and clearance by sight.')


def run(args,data,jobs,fd):
    saved=0
    with station(args.live,fd) as (bus,gpio):
        for i,joint in enumerate(jobs,1):
            first,source=starting_count(joint,data,args.at)
            while True:
                show_joint(i,len(jobs),joint,first,source,data)
                if args.live:
                    token='arm {} {}'.format(joint,first)
                    answer=prompt(fd,'If this start is clear type "'+token+'", skip, or q to quit')
                    if answer=='skip':
                        break
                    if answer in ('','q'):
                        return data
                    c.need(answer==token,'Arm text did not match. No output.')
                else:
                    c.say('BLUETOOTH PRACTICE. No relay, PWM or save.')
                final=trim(fd,bus,gpio,args,data,joint,first)
                c.say(joint,'last command',final,'ticks.')
                if not args.live:
                    c.say('Rehearsal finished. No calibration written.')
                    break
                c.say('Save only if this joint held drawing zero BEFORE release, with no binding.')
                token='save {}'.format(final)
                answer=prompt(fd,'With power off type "'+token+'", retry, skip, or q to quit')
                if answer in ('','q'):
                    return data
                if answer=='retry':
                    first,source=final,'last command, unsaved. Check the start again'
                    continue
                if answer=='skip':
                    break
                c.need(answer==token,'Save text did not match. Center discarded.')
                c.verify(bus,report=False)
                data=save(data,joint,final,saved==0)
                saved+=1
                break
    return data


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter,
                              allow_abbrev=False)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--check-pad',action='store_true',help='Check idle reports without hardware output')
    mode.add_argument('--live',action='store_true',help='Attended trim and explicit saves')
    mode.add_argument('--practice',action='store_true',help='Bluetooth rehearsal only')
    p.add_argument('joints',nargs='*',metavar='JOINT',help='Optional names in order, including previously saved joints')
    p.add_argument('--device',default='auto',help='Bluetooth event node, default auto')
    p.add_argument('--at',type=int,help='Previously verified starting tick for ONE named joint')
    args=p.parse_args(argv)
    active=args.live or args.practice
    if not active and (args.joints or args.at is not None):
        p.error('Use --practice or --live with a joint or tick settings.')
    if args.at is not None and len(args.joints)!=1:
        p.error('--at requires exactly one explicit joint.')
    try:
        validate_modules()
        if args.check_pad:
            with power.pair.stop_handlers():
                check_pad(args.device)
            return 0
        if not active:
            status(read(False))
            c.say('Offline. No hardware access.')
            return 0
        c.need(sys.stdin.isatty() and sys.stdout.isatty(),'Use an attended SSH terminal.')
        fd=sys.stdin.fileno()
        c.need(termios.tcgetattr(fd)[3] & termios.ICANON,'Use normal line input with Enter.')
        with power.pair.stop_handlers(), (c.HERE/'.center14.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            data=read(args.live)
            jobs=seq.plan(args.joints) if args.joints else remaining(data)
            if not jobs:
                status(data)
                c.say('No pending centers. To revisit a joint, name it explicitly.')
                return 0
            for j in jobs:
                starting_count(j,data,args.at)
            c.say('Step 16 v3 |', 'LIVE, Bluetooth' if args.live else 'PRACTICE, Bluetooth')
            c.say('Order',' -> '.join(jobs))
            c.say('Manual trim for all 18 joints. No preset center window. Release L1 at any sign of binding.')
            data=run(args,data,jobs,fd)
            status(data)
            if args.practice:
                c.say('Practice finished without changing any centers.')
            elif remaining(data):
                c.say('Rerun --live to resume unrecorded joints.')
        return 0
    except (KeyboardInterrupt,Exception) as exc:
        if args.live:
            print('Switch servo power off. Keep all limbs supported.',file=sys.stderr)
        print('Stopped.',str(exc) or 'Interrupted. Check saved centers with python3 calibrate16.py.',file=sys.stderr)
        return 1


if __name__=='__main__':
    sys.exit(main())
