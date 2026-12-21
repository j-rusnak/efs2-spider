"""Optional Jetson access for a dedicated, unloaded, supported two-joint fixture."""
import time
import signal
from contextlib import ExitStack
from statics import require
from jetson12 import bus_open, USBPad, wait_for, stop, PERIOD
from servo12 import DedicatedPCA, Channel


def inspect_board(bus,addr,channels):
    rb=bus.read_byte_data
    m1,m2,p=(rb(addr,r) for r in (0,1,0xfe))
    print('Read only  board {:#04x}  MODE1={:#04x} MODE2={:#04x} PRE_SCALE={}'.format(addr,m1,m2,p))
    if m1&16:
        print('Oscillator asleep. The divider can be a reset default.')
    values=[]
    for j,ch in zip('ka',channels):
        base=6+4*ch
        a,b,c,d=[rb(addr,base+i) for i in range(4)]
        start=a+((b&15)<<8)
        end=c+((d&15)<<8)
        width=(end-start)%4096
        if d&16 or b&16 or not width or m1&16:
            width=None
        print('{} ch{}  {}'.format(j,ch,'no usable programmed width' if width is None else
                                  str(width)+' ticks programmed'))
        values.append(width)
    print('These registers cannot tell you the physical joint angles or whether OE is enabled.')
    return p,values


def raw_channels(arm,leg,addr,channels,divider,starts,windows,ankle_address=None):
    """Tick-space bounds, without an angular calibration. Only for a manual one-tick jog."""
    require(arm in ('k','a') and 3<=divider<=255,'Check divider and joint')
    addresses=[addr,addr if ankle_address is None else ankle_address]
    require(len(channels)==2 and len(set(zip(addresses,channels)))==2 and
            all(0<=x<16 for x in channels) and all(0x40<=a<=0x67 for a in addresses),'Invalid wiring')
    cal,counts={},{}
    lo,hi=windows
    for j,ch,width,address in zip('ka',channels,starts,addresses):
        a,b=(lo,hi) if arm==j else (width,width)
        require(0<a<=width<=b<4096 and (arm!=j or a<b),'Check known starts and approved tick window')
        cal[leg,j]=Channel(address,ch,divider,None,a,width,None,b,None,None)
        counts[leg,j]=width
    return cal,counts


class Jog:
    """Require neutral between stick taps. A held or bouncing stick cannot auto-repeat."""
    def __init__(self,counts,key,lo,hi):
        self.key=key
        self.counts=dict(counts)
        self.lo,self.hi=lo,hi
        self.last=-1.e9
        self.neutral=True

    def step(self,lx,t):
        require(-1<=lx<=1,'Bad stick value')
        if abs(lx)<.18:
            self.neutral=True
        if not self.neutral or abs(lx)<.65:
            return False
        self.neutral=False
        if t-self.last<.35:
            return False
        n=self.counts[self.key]+(1 if lx>0 else -1)
        if not self.lo<=n<=self.hi:
            print('At configured tick bound. No change.',flush=True)
            return False
        self.counts[self.key]=n
        self.last=t
        return True


def powered(a,cal,frames=None,start=None):
    """No background motion. Physical enable and a separate attended USB hold required."""
    require(a.write_pwm and a.supported and a.device and a.bus is not None,
            'Requires --write-pwm --supported --device PATH --bus N')
    import servo_power14 as power
    require(set(cal)=={(a.leg,'k'),(a.leg,'a')} and cal[a.leg,'k'].address==a.address,
            'Check the leg and knee board address.')
    if frames is None:
        require(set(start)==set(cal) and all(280<=v<=335 for v in start.values()) and
                280<=a.window[0]<a.window[1]<=335, 'Verify manual jog starts and bounds in 280..335 ticks.')
    from evdev import InputDevice, ecodes
    with ExitStack() as ctx:
        for sig in (signal.SIGTERM,signal.SIGHUP):
            ctx.callback(signal.signal,sig,signal.signal(sig,stop))
        dev=InputDevice(a.device)
        ctx.callback(dev.close)
        require(dev.info.bustype==3,'Use a wired USB controller')
        pad=USBPad(dev,ecodes,*a.right_axes)
        pad.latch_pose=True
        bus,unit=power.connect(ctx,a,cal)
        gate=power.FrameGate(unit)
        driver=DedicatedPCA(bus,cal)
        power.driver_cleanup(ctx,driver,unit)
        driver.open()
        if frames is None:
            jog=Jog(start,(a.leg,a.joint),*a.window)
            print('Manual jog. One left-stick tap right = +1 tick. Left = -1 tick. Recenter after each.',flush=True)
        print('Release and center for 0.5 s, then hold L1 for automatic power. Release, R1 or Circle stops.',flush=True)
        active=False
        index=0
        last_name=''
        t0=deadline=time.monotonic()
        while True:
            wait_for(deadline)
            now=time.monotonic()
            require(now-deadline<PERIOD,'Missed control deadline')
            p=pad.get()
            require(not p.pose,'R1 stop.')
            if not active:
                require(now-t0<30.,'Enable timeout')
            if active and not p.hold:
                return
            allowed=gate.allow(p,time)
            if allowed:
                if not active:
                    active=True
                    armed=now
                if frames is None:
                    require(now-armed<90.,'Jog session timeout')
                    if jog.step(p.lx,now) or index==0:
                        driver.send(jog.counts,now+PERIOD)
                        print('k {}   a {} ticks'.format(*(jog.counts[a.leg,j] for j in 'ka')),flush=True)
                else:
                    row=frames[index]
                    driver.send(row.counts,now+PERIOD)
                    if row.name!=last_name:
                        if row.name:
                            print('Hold {}  K-relative ({:.3f}, {:.3f}) mm'.format(row.name,row.x,row.z),flush=True)
                        last_name=row.name
                    if index==len(frames)-1:
                        unit.off()
                        print('Path complete. Ending at home.')
                        return
                index+=1
            finish=time.monotonic()
            require(finish-now<PERIOD,'Frame deadline exceeded')
            # No catch-up frames. Give the fixture at least 20 ms between commands.
            deadline=now+PERIOD
