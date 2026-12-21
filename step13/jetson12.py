"""Linux hardware adapters for Step 12. Importing this file opens nothing."""
import select
import signal
import time
from contextlib import ExitStack
from imu_log11 import opened, unpack14
from step10 import pad_axes
from attitude11 import calibrate
from loop12 import Pad, AlignedObserver
from servo12 import DedicatedPCA, prepare
from statics import require

PERIOD=.02  # 50 Hz, best effort


def inputs():
    from evdev import InputDevice, list_devices
    for path in sorted(list_devices()):
        try:
            dev=InputDevice(path)
            try:
                print(path,dev.name)
            finally:
                dev.close()
        except OSError as exc:
            print(path,exc)


def bus_open(index):
    require(type(index) is int and index>=0,'Supply the actual I2C bus number')
    try:
        from smbus2 import SMBus
    except ImportError:
        from smbus import SMBus
    return SMBus(index)


def board(args):
    addr=args.board
    require(0x40<=addr<=0x67,'Check board address')
    with ExitStack() as stack:
        if args.prepare is not None:
            import center14 as c
            import fcntl
            require(args.power_disconnected, 'Physical isolation required for single-board preparation.')
            require(args.bus==1 and addr in c.BOARDS and args.prepare==c.P,
                    'Check robot address and prescale. Use center14.py prepare --relays-off.')
            lock=stack.enter_context(open(str(c.HERE / '.center14.lock'), 'a'))
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            bus=stack.enter_context(c.hardware())
            c.verify(bus,ready=False)
            prepare(bus,addr,args.prepare)
        else:
            bus=bus_open(args.bus)
            stack.callback(bus.close)
        print('0x{:02x} MODE1=0x{:02x} MODE2=0x{:02x} PRE_SCALE={}'.format(
              addr,bus.read_byte_data(addr,0),bus.read_byte_data(addr,1),bus.read_byte_data(addr,0xfe)))


class USBPad:
    """Use current state, including on older Jetson evdev versions.
    Do not equate a held, unchanging stick with a missing controller.
    """
    def __init__(self,dev,ec,rx,ry,profile=None):
        import pad13
        self.dev,self.ec=dev,ec
        self.raw_keys=set()
        self.profile=None
        self.axis_source=dev
        self.uses_live_axes=False
        if profile is not None or pad13.playstation(dev):
            # Never guess a PlayStation layout. A measured profile supersedes legacy axes.
            p=pad13.load(dev,ec) if profile is None else pad13.validate(profile,dev,ec)
            self.profile=p
            self.axes=tuple(p['axes'])
            self.centers=tuple(p['centers'])
            self.signs=tuple(p['signs'])
            # The older evdev capabilities snapshot does not track moving sticks.
            # Use the same EVIOCGABS queries as the mapper, including in --walk.
            self.axis_source=pad13.LiveAxes(dev,p['device']['ranges'])
            self.uses_live_axes=True
            self.hold_key,self.pose_key,self.stop_key=(p['buttons'][k] for k in ('L1','R1','Circle'))
        else:
            cap=dev.capabilities(absinfo=True)
            codes=set(cap.get(ec.EV_KEY,[]))
            self.axes=(ec.ABS_X,ec.ABS_Y,getattr(ec,rx),getattr(ec,ry))
            require(len(set(self.axes))==4 and set(self.axes)<=set(dict(cap.get(ec.EV_ABS,[]))),
                    'Missing stick axes. Check device and --right-axes')
            self.centers=None
            self.signs=(1,1,1,1)
            self.hold_key,self.pose_key,self.stop_key=ec.BTN_TL,ec.BTN_TR,ec.BTN_EAST
            require({self.hold_key,self.pose_key,self.stop_key}<=codes,'Check L1, R1 and Circle mappings')
        self.poll=select.poll()
        self.poll.register(dev.fd,select.POLLIN)

    def get(self):
        ec,d=self.ec,self.dev
        flags=self.poll.poll(0)
        if flags:
            require(not any(f&(select.POLLHUP|select.POLLERR|select.POLLNVAL) for _,f in flags),
                    'Gamepad disconnected')
        # Latch even a brief release or stop between samples.
        released=stop=brief_pose=False
        for attempt in range(8):
            if not flags:
                break
            try:
                for e in d.read():
                    require(not (e.type==ec.EV_SYN and e.code==getattr(ec,'SYN_DROPPED',3)),
                            'Controller event queue overflow')
                    if e.type==ec.EV_KEY:
                        released |= (e.code==self.hold_key and e.value==0)
                        stop |= (e.code==self.stop_key and e.value!=0)
                        if getattr(self,'latch_pose',False):
                            brief_pose |= (e.code==self.pose_key and e.value!=0)
            except BlockingIOError:
                flags=[]
                break
            flags=self.poll.poll(0)
        require(not flags,'Stale gamepad event queue')
        raw=pad_axes(self.axis_source,self.axes,self.centers)
        a=tuple(v*s for v,s in zip(raw,self.signs))
        self.raw_keys=keys=set(d.active_keys())
        return Pad(*a,self.hold_key in keys and not released,brief_pose or self.pose_key in keys,
                   bool(stop or self.stop_key in keys))


def imu_sample(bus,addr,ar,gr):
    a=time.monotonic()
    block=bus.read_i2c_block_data(addr,0x3b,14)
    b=time.monotonic()
    require(b-a<PERIOD,'Slow IMU transaction')
    return unpack14(block,.5*(a+b),ar,gr)


def check_sample_age(t,now):
    require(0<=now-t<PERIOD,'Stale IMU or input sample')


def advance_deadline(deadline,now):
    require(now-deadline<2*PERIOD,'Missed more than one scheduling period')
    # Do not send late frames in a burst.
    nex=deadline+PERIOD
    if nex<=now:
        nex=now+PERIOD
    return nex


def wait_for(t):
    remaining=t-time.monotonic()
    if remaining>0:
        time.sleep(remaining)


def stop(signum,frame):
    raise KeyboardInterrupt


def live(a,ctrl,log):
    """Wait for release -> centered L1. After activation all exits are terminal."""
    if a.write_pwm and not a.bench:
        # Confirm the measured envelope and neutral pose before opening any device.
        from leg_guard15 import packed
        guard=ctrl.check.guard
        guard.require_measured()
        neutral=packed(dict.fromkeys(ctrl.check.order,0.))
        at_zero=guard.evaluate(neutral,neutral,ctrl.check.limits)
        require(at_zero.reserve>guard.data.gap+1.e-7,'Neutral clearance too small. No power enabled.')
        import center14 as c
        rows=c.read_map()['joints']
        for key,row in ctrl.check.channels.items():
            joint='.'.join(key)
            require(rows[joint]['zero_ticks']==row.zero and rows[joint]['prescale']==row.prescale,
                    joint+' needs a matching measured Step 14 center and prescale.')
    from evdev import InputDevice, ecodes
    with ExitStack() as stack:
        for sig in (signal.SIGTERM,signal.SIGHUP):
            stack.callback(signal.signal,sig,signal.signal(sig,stop))
        d=InputDevice(a.device)
        stack.callback(d.close)
        pad=USBPad(d,ecodes,*a.right_axes)
        print('Input',a.device,d.name,flush=True)
        if a.write_pwm:
            require(d.info.bustype==3,'Use a USB gamepad for powered tests')
        bus=None
        if a.write_pwm:
            import servo_power14 as power
            bus,unit=power.connect(stack,a,ctrl.check.channels)
            gate=power.FrameGate(unit)
        elif not a.bench:
            bus=bus_open(a.bus)
            stack.callback(bus.close)
        # Enter the IMU context first so that output cleanup runs before restoring sleep.
        if not a.bench:
            ar,gr=stack.enter_context(opened(bus,a.imu,1./PERIOD,a.wake))
        # Preflight the board with *no pulses*. Cleanup even on a partial setup.
        driver=None
        if a.write_pwm:
            driver=DedicatedPCA(bus,ctrl.check.channels)
            power.driver_cleanup(stack,driver,unit)
            driver.open()
        obs=None
        if a.bench:
            print('Fixture mode. No IMU. Release L1 and center both sticks.',flush=True)
        else:
            print('Release L1 and center both sticks. Hold the body still for 2 s.',flush=True)
        if not a.bench:
            gyro_config=bus.read_byte_data(a.imu,0x1b)
            accel_config=bus.read_byte_data(a.imu,0x1c)
            raw=[]
            while not raw or raw[-1].t-raw[0].t<2.:
                require(not pad.get().stop,'Circle pressed')
                raw.append(imu_sample(bus,a.imu,ar,gr))
                wait_for(raw[-1].t+PERIOD)
            obs=AlignedObserver(calibrate(raw,2.,.04),a.imu_mm,kf=a.kf,max_dt=.04)
        print('Release and center for 0.5 s. Then hold L1. Release L1 or press Circle to exit.',flush=True)
        if driver:
            print('Automatic servo relays. Keep centered through startup. Use a physical cutoff.',flush=True)
        origin=deadline=time.monotonic()
        last_report=-1.
        while True:
            wait_for(deadline)
            start=time.monotonic()
            if start-origin>=a.seconds:
                break
            require(start-deadline<PERIOD,'Control wake-up late')
            request=pad.get()
            if obs is None:
                stamp=start
                if driver and not gate.allow(request,time,ctrl.cfg.dead):
                    request=request._replace(hold=False)
                result=ctrl.step(stamp-origin,request)
            else:
                require(bus.read_byte_data(a.imu,0x1b)==gyro_config and
                        bus.read_byte_data(a.imu,0x1c)==accel_config and
                        not (bus.read_byte_data(a.imu,0x6b)&0xe0),'IMU configuration changed')
                sample=imu_sample(bus,a.imu,ar,gr)
                stamp=sample.t
                fix=obs.step(sample)
                if driver:
                    from loop12 import tilt
                    from math import radians
                    if not gate.allow(request,time,ctrl.cfg.dead,tilt(fix.R)<=radians(2.)):
                        # Keep the observer and controller clock running while the
                        # relay contacts settle. First live frame stays drawing zero.
                        request=request._replace(hold=False)
                result=ctrl.step(stamp-origin,request,fix.R)
            if result is not None:
                check_sample_age(start,time.monotonic())
                if driver:
                    driver.send(result.pulses,start+PERIOD)
                    require(time.monotonic()-start<PERIOD,'PWM transmission overran frame')
                log.record(result,request,time.monotonic()-start)
                if result.t-last_report>=.5:
                    print(log.short(result),flush=True)
                    last_report=result.t
            elif start-origin-last_report>=1.:
                if obs is not None:
                    from rigid import angles
                    from math import degrees
                    print('IMU roll, pitch, relative yaw (deg) ',[round(degrees(x),2) for x in angles(fix.R)])
                print('Waiting for centered L1. Sticks {}  L1={}  R1={}'.format(
                    tuple(round(v,2) for v in request[:4]),request.hold,request.pose),flush=True)
                last_report=start-origin
            deadline=advance_deadline(deadline,time.monotonic())
