"""Step 11. Calibrate MPU-6050 data and estimate R_WB on SO(3).

No device access. Raw records are signed counts. After conversion all rates
are radians/s and specific force is in g. R_BI takes sensor vectors to B.
"""
import csv
from collections import namedtuple
from math import atan2, hypot, radians, sqrt, isfinite, sin
from rigid import ZERO, I, add, sub, dot, tr, mm, mv, mul, exp6, rpy
from statics import require, vector, number, cross

ASCALE={2:16384.,4:8192.,8:4096.,16:2048.}
GSCALE={250:131.,500:65.5,1000:32.8,2000:16.4}
HEADER='time_s ax ay az gx gy gz accel_range_g gyro_range_dps'.split()
Raw=namedtuple('Raw','t accel gyro ar gr')
Fix=namedtuple('Fix','t R omega accel trust')
Cal=namedtuple('Cal','bias mean_force start first_index ar gr')


def norm(x):
    return sqrt(dot(x,x))


def unit(x):
    n=norm(x)
    require(isfinite(n) and n>1.e-12,'Cannot normalize a zero or invalid direction')
    return mul(1./n,x)


def rotation(R):
    require(len(R)==3,'A rotation needs three rows')
    rows=tuple(vector(row,'rotation row') for row in R)
    require(max(abs(x-y) for a,b in zip(mm(rows,tr(rows)),I)
                for x,y in zip(a,b))<1.e-7 and dot(cross(rows[0],rows[1]),rows[2])>0.,
            'Mount must be a right-handed rotation')
    return rows


def orthogonal(R):
    # Remove roundoff while retaining the predicted up direction.
    z=unit(R[2])
    y=unit(cross(z,R[0]))
    return cross(y,z),y,z


def dR(w,dt):
    return exp6(tuple(w)+ZERO,dt).R


def pair_mount(level_I,nose_up_I):
    """Two static mean specific forces. Raise the nose only, with zero roll.
    Rows are the three body unit axes expressed in sensor coordinates.
    """
    z=unit(level_I)
    tilted=unit(nose_up_I)
    d=dot(tilted,z)
    x0=sub(tilted,mul(d,z))
    require(d>0. and norm(x0)>sin(radians(5.)),
            'Use two distinct still poses, level then nose raised by more than 5 degrees')
    x=unit(x0)
    return rotation((x,cross(z,x),z))


def force_angles(f):
    x,y,z=unit(f)
    require(hypot(y,z)>1.e-7,'Near vertical body X, initial roll is ambiguous')
    return atan2(y,z),atan2(-x,hypot(y,z))


def raw_units(s,offset=ZERO,gain=(1.,1.,1.)):
    number(s.t,'time')
    require(s.ar in ASCALE and s.gr in GSCALE,'Unknown MPU-6050 range')
    require(len(s.accel)==len(s.gyro)==3,'Expected triples of counts')
    require(all(type(x)==int and -32768<x<32767 for x in tuple(s.accel)+tuple(s.gyro)),
            'Clipped or invalid count. Check the configured ranges.')
    a=tuple(((v/ASCALE[s.ar])-b)*g for v,b,g in zip(s.accel,offset,gain))
    w=tuple(radians(v/GSCALE[s.gr]) for v in s.gyro)
    return a,w


def read_raw(path):
    with open(path,encoding='utf-8-sig',newline='') as fp:
        it=csv.reader(fp,strict=True)
        require(next(it,None)==HEADER,'Expected '+','.join(HEADER))
        for i,row in enumerate(it,2):
            require(len(row)==9,'Unexpected columns on line '+str(i))
            a,b,c,d,e,f,ar,gr=map(int,row[1:])
            yield Raw(float(row[0]),(a,b,c),(d,e,f),ar,gr)


def write_raw(fp,records):
    w=csv.writer(fp)
    w.writerow(HEADER)
    for s in records:
        raw_units(s)
        w.writerow([s.t,*s.accel,*s.gyro,s.ar,s.gr])


def mean(xs):
    return tuple(sum(v)/len(xs) for v in zip(*xs))


def calibrate(records,seconds=2.,max_dt=.1,offset=ZERO,gain=(1.,1.,1.)):
    """Infer constant bias in I. The caller must ensure a genuine stationary interval."""
    require(number(seconds,'calibration seconds')>0. and number(max_dt,'max dt')>0.,
            'Use positive calibration time and max dt')
    require(len(records)>=2,'Recording is too short')
    offset=vector(offset,'accelerometer offset')
    gain=vector(gain,'accelerometer gain')
    require(min(gain)>0,'Accelerometer gains must be positive')
    base=records[0]
    acc,gyro=[],[]
    for i,s in enumerate(records):
        a,w=raw_units(s,offset,gain)
        require((s.ar,s.gr)==(base.ar,base.gr),'Sensor range changed during calibration')
        if i:
            require(0<s.t-records[i-1].t<=max_dt+1.e-10,'Invalid startup time step')
        acc.append(a)
        gyro.append(w)
        if s.t-base.t>=seconds-1.e-10:
            break
    require(len(acc)>=10 and s.t-base.t>=seconds-1.e-10,'Need a longer stationary recording')
    am,wm=mean(acc),mean(gyro)
    require(abs(norm(am)-1.)<.10 and max(norm(sub(x,am)) for x in acc)<.10,
            'Startup force is inconsistent with a still IMU. Check range, offset and motion.')
    require(norm(wm)<radians(10) and max(norm(sub(x,wm)) for x in gyro)<radians(2),
            'Startup rotation or gyro offset is too large. Hold the sensor still.')
    return Cal(wm,am,s.t,i+1,base.ar,base.gr)


def weight(magnitude,full,off):
    return max(0.,min(1.,(off-abs(magnitude-1.))/(off-full)))


class Observer:
    """Gyro prediction and gravity alignment. No absolute heading measurement."""
    def __init__(self,cal,R_BI=I,heading=0.,kf=2.,full=.04,off=.18,max_dt=.1,
                 offset=ZERO,gain=(1.,1.,1.)):
        self.mount=rotation(R_BI)
        self.cal=cal
        self.offset=vector(offset,'accelerometer offset')
        self.gain=vector(gain,'accelerometer gain')
        require(min(self.gain)>0,'Accelerometer gains must be positive')
        self.kf=number(kf,'filter gain')
        self.full=number(full,'full-weight tolerance')
        self.off=number(off,'zero-weight tolerance')
        self.max_dt=number(max_dt,'maximum dt')
        require(0.<=self.full<self.off<1. and self.max_dt>0 and self.kf>=0,
                'Invalid filter tuning')
        self.t=cal.start
        f=mv(self.mount,cal.mean_force)
        self.R=rpy(*force_angles(f),number(heading,'heading'))
        self.fix=Fix(self.t,self.R,ZERO,f,weight(norm(f),self.full,self.off))

    def force_at_origin(self,f,w,dt):
        """Step 11 uses the raw location. Derived observers may correct an offset."""
        return f

    def step(self,s):
        a,w=raw_units(s,self.offset,self.gain)
        require((self.cal.ar,self.cal.gr)==(s.ar,s.gr),'Sensor range changed. Recalibrate.')
        dt=s.t-self.t
        require(0.<dt<=self.max_dt+1.e-10,'Repeated, reversed or stale sample. Restart from a still window.')
        require(self.kf*dt<1.,'Reduce the filter gain or increase the sample rate')
        f=mv(self.mount,a)
        omega=mv(self.mount,sub(w,self.cal.bias))
        f=self.force_at_origin(f,omega,dt)
        Rminus=mm(self.R,dR(omega,dt))
        trust=weight(norm(f),self.full,self.off)
        # Measured up CROSS predicted up. The sign is for right multiplication.
        if trust>0.:
            e=cross(unit(f),Rminus[2])
            Rminus=mm(Rminus,dR(mul(self.kf*trust,e),dt))
        self.R=orthogonal(Rminus)
        self.t=s.t
        self.fix=Fix(s.t,self.R,omega,f,trust)
        return self.fix
