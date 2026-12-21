"""One sampled update of the spider. Values in radians, mm and seconds.
No hardware imports. The observer and position reference have separate state.
"""
from collections import namedtuple
from math import radians, exp, hypot, atan2, isfinite
from statics import require, number, support, cross, vector
from rigid import I, Pose, ZERO, add, sub, mul, mv, tr, mm, angles, rpy, dot, transform
from attitude11 import dR, norm, unit, orthogonal, Observer
from balance11 import control, targets, bound
from workspace import JOINTS
from spider_math_hip import rz, ik2, fk2, body_fk, MOUNTS
from step7 import analyze
from leg_frames import LEGS, home_targets
from gait import schedule
from direction import sticks, slew, advance, in_body, Contacts
from servo12 import FrameCheck

Pad=namedtuple('Pad','lx ly rx ry hold pose stop')
RELEASED=Pad(0.,0.,0.,0.,False,False,False)
CENTER=RELEASED._replace(hold=True)
Frame=namedtuple('Frame','t state measured requested correction pose twist stance margin sigma q pulses feet')
Settings=namedtuple('Settings','period lift speed turn ramp turn_ramp dead kt cap tilt_req tilt_limit '
                    'abort_tilt rise rise_rate sigma margin frame gait')
# Trial values for simulation. Change on the CLI to suit measured limits.
DEFAULT=Settings(6.,12.,4.,radians(1.),6.,radians(2.),.12,2.,radians(5.),radians(2.),
                 radians(5.),radians(10.),5.,4.,5.,10.,'body','ripple')


def validate(s):
    for k in s._fields[:-2]:
        number(getattr(s,k),k)
    require(s.frame in ('body','world') and s.gait in ('ripple','wave','tripod'),
            'Check frame or gait')
    require(s.period>=1. and min(s.lift,s.speed,s.turn,s.ramp,s.turn_ramp,s.cap,s.sigma,s.rise_rate)>0,
            'Check gait and rate settings')
    require(0.<=s.dead<.5 and min(s.kt,s.margin,s.rise,s.tilt_req)>=0 and
            s.tilt_req<=s.tilt_limit<s.abort_tilt<radians(60),'Check tilt and input settings')


def offset_acceleration(r,omega,alpha):
    """Acceleration at the IMU relative to the body origin, in mm/s^2."""
    return add(cross(alpha,r),cross(omega,cross(omega,r)))


class AlignedObserver(Observer):
    """Optional lever-arm correction for p_BI measured in body mm.
    Start from rest. Filter gyro differentiation, not the gyro integration.
    """
    def __init__(self,cal,imu_mm=None,**options):
        super().__init__(cal,R_BI=I,**options)
        self.arm=vector(imu_mm,'IMU position in mm') if imu_mm is not None else ZERO
        self.alpha=ZERO

    def force_at_origin(self,f,w,dt):
        if not any(self.arm):
            return f
        k=1.-exp(-dt/.06)
        diff=mul(1./dt,sub(w,self.fix.omega))
        self.alpha=add(mul(1-k,self.alpha),mul(k,diff))
        return sub(f,mul(1./9806.65,offset_acceleration(self.arm,w,self.alpha)))


def stick_scalar(x,dead):
    return (1. if x>=0 else -1.)*max(0.,(abs(x)-dead)/(1.-dead))


def rotate_between(a,b):
    v=cross(a,b)
    return I if norm(v)<1.e-12 else dR(unit(v),atan2(norm(v),dot(a,b)))


def tilt(R):
    return atan2(hypot(*R[2][:2]),R[2][2])


def cone(R,limit):
    """Project the command into a cone around vertical, avoiding accumulated excess tilt."""
    t=tilt(R)
    if t<=limit:
        return R
    axis=unit(cross((0.,0.,1.),R[2]))
    return orthogonal(mm(R,dR(axis,t-limit)))


class Controller:
    def __init__(self,s=DEFAULT,bench=None,cal=None,limits=None,clearance=None):
        validate(s)
        self.cfg=s
        self.bench=bench
        self.check=FrameCheck(bench,cal,limits,clearance)
        self.plan=Pose(I,ZERO)
        self.home=home_targets()
        self.contacts=Contacts(self.home)
        self.timing=schedule(s.gait)
        self.group=0
        self.next_lift=0.
        self.cmd=ZERO
        self.filtered=ZERO
        self.offset=ZERO
        self.last=None
        self.state='WAIT'
        self.released=False
        self.lifts=0

    def step(self,t,pad,R=I):
        """A disconnected input must raise in the adapter. A stopped instance cannot resume."""
        require(self.state!='STOP','Stopped. Start a new run.')
        try:
            return self._step(t,pad,R)
        except Exception:
            self.state='STOP'
            raise

    def _step(self,t,pad,R):
        number(t,'timestamp')
        dt=.02 if self.last is None else t-self.last
        self.last=t
        s=self.cfg
        axes=vector(pad[:4],'sticks',4)
        require(0.<dt<=.04+1.e-9,'Stale or invalid control tick')
        require(max(map(abs,axes))<=1.,'Invalid joystick axis')
        require(not pad.stop,'Circle stop requested')
        require(all(isfinite(x) for row in R for x in row),'Invalid orientation estimate')
        require(tilt(R)<s.abort_tilt,'Measured body tilt exceeds stop threshold')
        if self.state=='WAIT':
            neutral=max(hypot(*axes[:2]),abs(pad.rx),abs(pad.ry))<=s.dead and not pad.pose
            if not pad.hold:
                self.released=neutral
                return None
            if not (neutral and self.released):
                self.released=False
                return None
            require(tilt(R)<=radians(2.),'Start with body close to level')
            self.state='STAND'
            # First frame is always the calibrated drawing zero.
            pad=CENTER
            initial=True
        else:
            require(pad.hold,'L1 released')
            initial=False
        if self.bench:
            return self._bench(t,dt,pad)

        # Inputs are in the chosen horizontal frame. Only world drive uses IMU yaw.
        requested=ZERO if pad.pose else sticks(*pad[:3],s.speed,s.turn,s.dead)
        self.cmd=slew(self.cmd,requested,dt,s.ramp,s.turn_ramp)
        if not any(requested) and norm(self.cmd)<1.e-9:
            self.cmd=ZERO
        v=in_body(self.cmd,s.frame,angles(R)[2])
        # R1 changes the left stick to a tilt target. Left side up and nose down are positive.
        want=sticks(pad.lx,pad.ly,0.,s.tilt_req,0.,s.dead) if pad.pose else ZERO
        # Smooth sudden changes of posture and height before the feedback law.
        target=(want[1],want[0],-s.rise*stick_scalar(pad.ry,s.dead))
        self.filtered=add(self.filtered,mul(1-exp(-dt/.22),sub(target,self.filtered)))
        rd=self.filtered[:2]+(0.,)
        zd=self.filtered[2]
        result=control(R,rpy(*rd),kt=s.kt,cap=s.cap)
        corr=ZERO if initial else result.correction
        # Transport tilt increment into the planned body. No absolute heading feedback.
        omega=mv(rotate_between(R[2],self.plan.R[2]),corr)
        A=mm(self.plan.R,dR(omega,dt))
        Rc=cone(orthogonal(mm(rpy(0.,0.,v[2]*dt),A)),s.tilt_limit)
        old=self.plan
        x,y,_=advance(old.p[:2]+(angles(old.R)[2],),v,dt)
        z=old.p[2]+max(-s.rise_rate*dt,min(s.rise_rate*dt,zd-old.p[2]))
        self.plan=Pose(Rc,(x,y,z))
        yaw=angles(Rc)[2]
        # A log map of this actual command increment includes the tilt bound.
        D=mm(tr(old.R),Rc)
        h=mul(.5,(D[2][1]-D[1][2],D[0][2]-D[2][0],D[1][0]-D[0][1]))
        a=atan2(norm(h),.5*(D[0][0]+D[1][1]+D[2][2]-1))
        w=mul(a/(norm(h)*dt),h) if norm(h)>1.e-12 else ZERO
        vel=mv(tr(Rc),mul(1./dt,sub(self.plan.p,old.p)))
        twist=w+vel

        # No retargeting in midair. When input centers, finish the open swing.
        feet=self.contacts.at(t)
        if any(requested) and not self.contacts.air and t>=self.next_lift-1.e-10:
            group=self.timing.groups[self.group]
            self.contacts.lift(t,group,(x,y,yaw),v,self.home,self.timing,s.period,s.lift)
            feet=self.contacts.at(t)
            self.group=(self.group+1)%len(self.timing.groups)
            self.next_lift=t+s.period/len(self.timing.groups)
            self.lifts+=1
        stance=tuple(l for l in LEGS if l not in self.contacts.air)
        margin=support({l:feet[l].p for l in stance},self.plan.p)[1]
        require(margin>=s.margin and margin>0.,'Projected support margin too small')
        joints=targets(self.plan,twist,feet,self.check.limits,s.sigma)
        for l in LEGS:
            p=transform(self.plan,body_fk(MOUNTS[l],joints.angles[l]))
            require(norm(sub(p,feet[l].p))<1.e-6,l+' FK reconstruction failed')
        q={(leg,j):angle for leg in LEGS for j,angle in zip(JOINTS,joints.angles[leg])}
        pulses=self.check.check(q,dt)
        self.state='WALK' if any(requested) else ('LAND' if self.contacts.air or any(v) else 'STAND')
        return Frame(t,self.state,angles(R),rd[:2]+(v[2],),corr,self.plan,twist,stance,margin,joints.min_sigma,
                     q,pulses,feet)

    def _bench(self,t,dt,pad):
        # Supported two-joint fixture. Zero hip yaw. Stick right = outward, up = higher.
        s=self.cfg
        des=(s.rise*stick_scalar(pad.lx,s.dead),0.,-s.rise*stick_scalar(pad.ly,s.dead))
        self.filtered=add(self.filtered,mul(1-exp(-dt/.12),sub(des,self.filtered)))
        target=self.filtered
        self.offset=add(self.offset,bound(sub(target,self.offset),dt*s.rise_rate))
        x,z=fk2(0.,0.)
        k,a=ik2(x+self.offset[0],z+self.offset[2])
        info=analyze((0.,k,a))
        require(not info['inverse_blocks'] and info['sv'][-1]>=s.sigma,'Bench singularity')
        q={(self.bench,'k'):k,(self.bench,'a'):a}
        pulses=self.check.check(q,dt)
        self.state='BENCH'
        return Frame(t,self.state,None,None,None,None,None,(),None,info['sv'][-1],q,pulses,{})
