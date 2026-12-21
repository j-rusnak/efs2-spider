"""Step 12. Position-servo calibration, whole-frame validation and a dedicated PCA9685 bus adapter.
All angles in this module's CSV are degrees. The motion API supplies radians.
No hardware is imported here. Output is explicitly constructed by step12.py.
"""
import csv
from collections import namedtuple
from math import degrees, isfinite, radians
import time
from leg_frames import LEGS
from workspace import JOINTS, hip_caps
from leg_guard15 import Guard, packed, span
from statics import require, number

FIELDS = ('leg joint address channel prescale min_deg tick_min_angle tick_zero '
          'max_deg tick_max_angle max_deg_s max_deg_s2').split()
Channel = namedtuple('Channel', 'address channel prescale lo left zero hi right speed accel')
# The two angular endpoints are *usable* limits with the owner's margins already applied.


def keys(bench=None):
    if bench is not None:
        require(bench in LEGS, 'Unknown bench leg')
        return [(bench,'k'), (bench,'a')]
    return [(leg,j) for leg in LEGS for j in JOINTS]


def template(path,bench=None):
    with open(path,'x',newline='',encoding='utf-8') as stream:
        w=csv.writer(stream)
        w.writerow(FIELDS)
        for leg,j in keys(bench):
            w.writerow([leg,j]+['']*(len(FIELDS)-2))


def load(path,bench=None):
    channels, assignments, boards = {}, set(), {}
    with open(path,newline='',encoding='utf-8-sig') as stream:
        reader=csv.reader(stream,strict=True)
        require(next(reader,None)==FIELDS, 'Use the Step 12 calibration header')
        for cells in reader:
            if not cells:
                continue
            label='Calibration line {} '.format(reader.line_num)
            require(len(cells)==len(FIELDS) and all(s.strip() for s in cells),
                    label+'has missing measurements')
            leg,j,addr,ch,pr,lo,l,c,hi,r,vm,am=[s.strip() for s in cells]
            key=(leg,j)
            require(key in keys(bench) and key not in channels,label+'unknown or duplicate joint')
            s=Channel(int(addr,0),int(ch),int(pr),float(lo),int(l),int(c),float(hi),int(r),
                      float(vm),float(am))
            require(0x40<=s.address<=0x67 and 0<=s.channel<16,label+'check address or channel')
            require((s.address,s.channel) not in assignments,label+'duplicate physical output')
            assignments.add((s.address,s.channel))
            require(3<=s.prescale<=255 and boards.setdefault(s.address,s.prescale)==s.prescale,
                    label+'use one measured prescale per board')
            require(-180<=s.lo<0<s.hi<=180 and 0<s.speed<1.e6 and 0<s.accel<1.e7,
                    label+'check usable travel and rate limits')
            require(all(0<n<4096 for n in (s.left,s.zero,s.right)) and
                    (s.left<s.zero<s.right or s.left>s.zero>s.right),
                    label+'need monotonic positive 12-bit widths, either direction')
            channels[key]=s
    missing=[l+'.'+j for l,j in keys(bench) if (l,j) not in channels]
    require(not missing, 'Missing calibration for '+', '.join(missing))
    return channels


def ticks(s,d):
    """Signed, two-slope interpolation. No extrapolation."""
    require(isfinite(d) and s.lo-1.e-9<=d<=s.hi+1.e-9, 'outside calibrated travel')
    q,n=(s.lo,s.left) if d<0 else (s.hi,s.right)
    return round(s.zero+(n-s.zero)*d/q)


def tick_angle(ch,count):
    # Convert the actual rounded tick back with the same piecewise-linear map.
    # Works for mirrored installations with a decreasing tick count.
    if count == ch.zero:
        return 0.
    end,angle=(ch.left,ch.lo) if (count-ch.zero)*(ch.left-ch.zero)>0 else (ch.right,ch.hi)
    return radians(angle*(count-ch.zero)/(end-ch.zero))


class FrameCheck:
    """Only accepted complete frames are committed. q,v,a are unquantized references."""
    def __init__(self,bench=None,channels=None,limits=None,clearance=None):
        self.order=keys(bench)
        self.channels=channels
        self.limits=hip_caps(limits) if bench is None else dict(limits or {})
        self.guard=Guard(clearance) if bench is None else None
        self.rounded=None
        if channels is not None:
            require(set(channels)==set(self.order),'Incorrect actuator coverage')
            for key,s in channels.items():
                lo,hi=self.limits.get(key,(-4.,4.))
                self.limits[key]=(max(lo,radians(s.lo)),min(hi,radians(s.hi)))
        for key in self.order:
            if key in self.limits:
                lo,hi=self.limits[key]
                require(lo<=0<=hi,'.'.join(key)+' zero outside usable limits')
        self.prev=self.rates=self.last_dt=None
        self.peak_speed=0.
        self.peak_accel=0.

    def check(self,q,dt):
        require(0.<number(dt,'frame time')<=.1 and set(q)==set(self.order),
                'Invalid time step or incomplete joint frame')
        rates,counts={},{}
        peak_speed,peak_accel=self.peak_speed,self.peak_accel
        for key in self.order:
            name='.'.join(key)
            v=number(q[key],name)
            if key in self.limits:
                lo,hi=self.limits[key]
                require(lo-1.e-11<=v<=hi+1.e-11,name+' outside guarded limits')
            if self.prev is None:
                require(abs(v)<1.e-8,name+' first request must be drawing zero')
                rate,acc=0.,0.
            else:
                rate=degrees(v-self.prev[key])/dt
                acc=2*(rate-self.rates[key])/(dt+self.last_dt)
            rates[key]=rate
            if self.channels is not None:
                s=self.channels[key]
                require(abs(rate)<=s.speed+1.e-8,name+' sampled speed exceeds limit')
                require(abs(acc)<=s.accel+1.e-6,name+' sampled acceleration exceeds limit')
                counts[key]=ticks(s,degrees(v))
            peak_speed=max(abs(rate),peak_speed)
            peak_accel=max(abs(acc),peak_accel)
        if self.guard is not None:
            if self.channels is None:
                before,after=packed(self.prev or q),packed(q)
            else:
                actual={key:tick_angle(self.channels[key],counts[key]) for key in self.order}
                before,after=span(self.prev or q,q,self.rounded or actual,actual)
            self.guard.check(before,after,self.limits)
            if self.channels is not None:
                self.rounded=actual
        # No update of accepted history or PWM return until the entire box passes.
        self.peak_speed,self.peak_accel=peak_speed,peak_accel
        self.prev,self.rates,self.last_dt=dict(q),rates,dt
        return counts


def blocks(channels,counts):
    """Prepare every board before the first write. Off for every unused channel.
    SMBus block length is limited to 32 data bytes. Send up to eight outputs at once.
    """
    require(channels and set(channels)==set(counts),'Incomplete pulse frame')
    b={}
    for key,s in channels.items():
        n=counts[key]
        require(type(n)==int and min(s.left,s.right)<=n<=max(s.left,s.right),
                'Pulse outside calibration')
        board=b.setdefault(s.address,{})
        require(s.channel not in board,'Duplicate output')
        board[s.channel]=[0,0,n&255,n>>8]
    todo=[]
    for addr in sorted(b):
        for start in (0,8):
            block=[]
            for j in range(start,start+8):
                block.extend(b[addr].get(j,[0,0,0,16]))
            if any(j in b[addr] for j in range(start,start+8)):
                todo.append((addr,0x06+4*start,block))
    return todo


class DedicatedPCA:
    """Dedicated internal-clock boards only. Requires preconfigured, calibrated
    PRE_SCALE and oscillator running. No guessing the board clock or resetting it.
    An independent physical power cutoff is essential. Writes are not atomic.
    """
    def __init__(self,bus,channels):
        require(channels,'Calibration required')
        self.bus,self.channels=bus,channels
        self.settings={s.address:s.prescale for s in channels.values()}
        self.ready=False
        self.touched=set()

    def open(self):
        # Read *all* boards first. No general-call writes, no wake or frequency change.
        rb=self.bus.read_byte_data
        for a,p in sorted(self.settings.items()):
            m=rb(a,0)
            require(not (m&0x50) and rb(a,0xfe)==p,
                    '0x{:02x} asleep, external clock or wrong PRE_SCALE'.format(a))
            require(rb(a,1)==4,'Expected non-inverted totem-pole MODE2=0x04 on dedicated board')
            for i in range(16):
                # Refuse to take over a running pulse train. Prepare with power isolated.
                require(rb(a,9+4*i)&0x10,'Board outputs must start FULL_OFF')
        for a in sorted(self.settings):
            self.touched.add(a)
            self.bus.write_byte_data(a,0xfd,0x10)
            self.bus.write_byte_data(a,0,0x20) # AI on, no group addressing
            require(rb(a,0)&0x7f==0x20,'PCA9685 MODE1 readback failed')
        self.ready=True

    def send(self,counts,deadline=None):
        require(self.ready,'Output inactive')
        todo=blocks(self.channels,counts)
        for addr,reg,block in todo:
            if deadline is not None:
                require(time.monotonic()<deadline,'Missed PWM write deadline')
            self.bus.write_i2c_block_data(addr,reg,block)

    def close(self):
        self.ready=False
        failed=[]
        for a in sorted(self.touched):
            try:
                self.bus.write_byte_data(a,0xfd,16)
            except OSError:
                failed.append(hex(a))
        require(not failed,'FULL_OFF failed at '+str(failed)+'. Use independent power cutoff.')


def prepare(bus,addr,prescale):
    """Dedicated board setup, with physical servo power disconnected.
    Explicit command only. Set the EXACT prescale to be used for calibration.
    """
    require(0x40<=addr<=0x67 and 3<=prescale<=255,'Check dedicated address and prescale')
    rb=bus.read_byte_data
    wb=bus.write_byte_data
    require(not rb(addr,0)&0x40,'External clock unsupported')
    wb(addr,0xfd,0x10)
    wb(addr,0,0x30)
    wb(addr,1,4)
    wb(addr,0xfe,prescale)
    wb(addr,0,0x20)
    time.sleep(.002)
    wb(addr,0xfd,0x10)
    require(rb(addr,0xfe)==prescale and rb(addr,0)&0x7f==0x20 and rb(addr,1)==4,
            'Board setup readback failed')
    require(all(rb(addr,9+4*i)&16 for i in range(16)),'FULL_OFF readback failed')
