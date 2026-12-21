"""Step 11. Kinematic tilt control and six-leg references. No actuator I/O."""
from collections import namedtuple
from math import atan2,radians
from attitude11 import norm,unit,dR
from rigid import mv,tr,mul,sub,add,dot,ZERO,I
from statics import number,vector,require,cross
from leg_frames import LEGS
from spider_math_hip import MOUNTS,G,body_fk,rz,joint_rates
from workspace import check_all
from step7 import analyze,TOL

Control=namedtuple('Control','error angle correction omega twist')
Targets=namedtuple('Targets','angles rates missing min_sigma')


def bound(v,limit):
    require(number(limit,'correction limit')>=0.,'Use a nonnegative correction limit')
    s=norm(v)
    return mul(limit/s,v) if s>limit else v


def up_error(R,Rd):
    """Target up cross estimated up, in aligned chassis component conventions."""
    u,ud=R[2],Rd[2]
    e=cross(ud,u)
    c=dot(ud,u)
    angle=atan2(norm(e),c)
    require(c>0,'Tilt error at or above 90 degrees. Outside this walking model.')
    return e,angle


def control(R,Rd=I,wd=ZERO,velocity_W=ZERO,kt=2.,cap=radians(10),height_rate=0.):
    """wd is the desired angular velocity expressed in the desired body.
    Carry it to the current body by the shortest rotation taking ud to u.
    For pure heading change wd = yaw_rate * ud, this yields yaw_rate * u.
    No correction about gravity. The cap applies only to tilt feedback.
    """
    kt=number(kt,'tilt gain')
    require(kt>=0.,'Tilt gain must be nonnegative')
    e,angle=up_error(R,Rd)
    Q=dR(unit(e),angle) if norm(e)>1.e-12 else I
    corr=bound(mul(kt,e),cap)
    omega=add(mv(Q,vector(wd,'desired angular rate')),corr)
    world=add(vector(velocity_W,'world velocity'),(0.,0.,number(height_rate,'height correction')))
    return Control(e,angle,corr,omega,omega+mv(tr(R),world))


def support_height(R,measured_q,foot_z,weights=None,geom=G,mounts=MOUNTS):
    """Optional world body Z in mm, using confirmed contacts with measured q.
    foot_z maps trusted stance legs to known world heights. The second
    output measures disagreement, a consistency check on these assumptions.
    """
    require(foot_z and set(foot_z)<=set(measured_q) and set(foot_z)<=set(mounts),
            'Confirmed contact heights and measured angles are required')
    if weights is not None:
        require(set(foot_z)<=set(weights),'Missing contact weight')
    pairs=[]
    for l,z in foot_z.items():
        a=1. if weights is None else number(weights[l],'weight')
        require(a>=0.,'Negative contact weight')
        x=body_fk(mounts[l],vector(measured_q[l],'measured angles'),geom)
        if a>0:
            pairs.append((a,number(z,'ground height')-dot(R[2],x)))
    require(pairs,'At least one trusted contact needs positive weight')
    z=sum(a*v for a,v in pairs)/sum(a for a,v in pairs)
    return z,max(abs(z-v) for a,v in pairs)


def height_rate(desired,observed,kh,max_rate):
    require(number(kh,'height gain')>=0. and number(max_rate,'max height rate')>=0.,
            'Invalid height settings')
    value=kh*(number(desired,'desired height')-number(observed,'observed height'))
    return max(-max_rate,min(max_rate,value))


def targets(T,twist,feet,limits=None,min_sigma=0.,geom=G,mounts=MOUNTS):
    """World foot Motion for all six legs. Input twist refers to the current T.
    Returns geometric joint positions at T and analytic instantaneous rates.
    """
    twist=vector(twist,'body twist',6)
    require(set(feet)==set(LEGS),'Need all six world targets')
    require(number(min_sigma,'min sigma')>=0.,'Negative singularity threshold')
    Q=tr(T.R)
    x={l:mv(Q,sub(feet[l].p,T.p)) for l in LEGS}
    checks=check_all(x,limits or {},geom,mounts)
    q,qd,missing={},{},set()
    low=float('inf')
    for l,info in checks.items():
        require(not info.problems,l+' '+', '.join(info.problems))
        data=analyze(info.q,geom)
        sigma=data['sv'][-1]
        require(not data['inverse_blocks'] and sigma>=min_sigma,
                l+' singular or below singular-value threshold')
        low=min(sigma,low)
        missing.update(l+' '+j for j in info.missing)
        q[l]=info.q
        vel=add(mv(Q,feet[l].v),sub(cross(x[l],twist[:3]),twist[3:]))
        qd[l]=joint_rates(info.q,rz(-mounts[l].alpha,vel),geom,tol=TOL)
    return Targets(q,qd,tuple(sorted(missing)),low)


def preview(T,twist,dt,next_feet,limits=None,min_sigma=0.,geom=G,mounts=MOUNTS):
    """Predict one short interval with a held body twist. Use future swing
    positions and the same stance anchors. Never advance the IMU estimate here.
    """
    from rigid import advance
    require(number(dt,'preview interval')>0.,'Preview interval must be positive')
    future=advance(T,twist,dt)
    return future,targets(future,twist,next_feet,limits,min_sigma,geom,mounts)
