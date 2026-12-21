"""Step 10 in SE(3). Flat floor, point contacts, full 3D chassis motion.

An offline kinematic planner. Angles in radians, seconds and mm. During
planning, rates use the gait clock r. All returned frames use seconds.
"""
from collections import namedtuple
from functools import lru_cache
from math import sin,cos,pi
from rigid import Pose, rpy, angles, mv, tr, advance, euler_kinematics, mul
from statics import require, number, vector, cross, MM, ZERO, add, sub, rz, dot
from trajectory import Motion, quintic
from gait import cycle, progress
from direction import Constant, Route, Drive


class Body(namedtuple('BodyState','R p w v alpha a')):
    """R_WB, p_W, angular velocity B, origin velocity W, alpha B, origin accel W."""
    __slots__=()

    @property
    def T(self):
        return Pose(self.R,self.p)

    @property
    def twist(self):
        return self.w+mv(tr(self.R),self.v)

    def retime(self,period):
        k=1./period
        return Body(self.R,self.p,mul(k,self.w),mul(k,self.v),
                    mul(k*k,self.alpha),mul(k*k,self.a))

    def relative(self,world):
        """Differentiate y_W=p_W+R x_B twice. World and relative are Motions."""
        Q=tr(self.R)
        x=mv(Q,sub(world.p,self.p))
        xd=sub(mv(Q,sub(world.v,self.v)),cross(self.w,x))
        xdd=mv(Q,sub(world.a,self.a))
        xdd=sub(xdd,cross(self.alpha,x))
        xdd=sub(xdd,cross(self.w,cross(self.w,x)))
        xdd=sub(xdd,mul(2.,cross(self.w,xd)))
        return Motion(x,xd,xdd)

    def mount_motion(self,world,m):
        x,xd,xdd=self.relative(world)
        return Motion(rz(-m.alpha,sub(x,m[:3])),rz(-m.alpha,xd),rz(-m.alpha,xdd))

    def configure_statics(self,state):
        """World horizontal support and vertical reactions, gravity in B."""
        state['R_WB']=self.R
        if state['gravity'] is None:
            return
        masses,g=state['masses'],state['g']
        up=self.R[2]
        for leg,q in state['poses'].items():
            geom,m=state['geom'],state['mounts'][leg]
            h,k,_=q
            beta=m.alpha+h
            K=add(m[:3],rz(beta,(geom.L0,0.,-geom.dz)))
            A=add(K,rz(beta,(geom.L1*cos(k),0.,geom.L1*sin(k))))
            # Positive k,a turn about negative local y. Each derivative of
            # potential includes only the assemblies distal to the joint.
            axes=((0.,0.,1.),rz(beta,(0.,-1.,0.)),rz(beta,(0.,-1.,0.)))
            centers=state['centers'][leg]
            state['gravity'][leg]=tuple(
                MM*g*sum(masses[j]*dot(up,cross(axis,sub(centers[j],origin)))
                         for j in range(i,3))
                for i,(axis,origin) in enumerate(zip(axes,(m[:3],K,A))))
            # Potential relative to the horizontal plane through the body origin.
            state['energy_J'][leg]=MM*g*sum(mass*dot(up,c) for mass,c in zip(masses,centers))


def ground(T,c):
    """Use horizontal body center, heading and nominal ground z in W.

    Tilt and height corrections must not displace the nominal ground pattern.
    """
    psi=angles(T.R)[2]
    return add((T.p[0],T.p[1],0.),rz(psi,c))


def target_on_lift(T,V,c,period,beta,frame='body'):
    """Predict a fixed floor anchor once at lift-off for a held command."""
    require(number(period,'period')>0 and 0<number(beta,'duty')<1,'Invalid gait timing')
    return ground(advance(T,V,period*(1.-beta/2.),frame),c)


class SpatialPath:
    repeating=False
    neutral_endpoints=False

    def ground_at(self,r,nominal):
        return ground(self.at(r).T,nominal)

    def extra_samples(self,slices):
        return ()


class TwistPath(SpatialPath):
    """Exact held six-component command with optional smooth speed ramps."""
    def __init__(self,cmd,period,heading,frame,total,plant):
        self.command=vector(cmd,'twist',6)
        self.period=number(period,'period')
        self.heading=number(heading,'initial yaw')
        self.start=Pose(rpy(0.,0.,self.heading),ZERO)
        self.total,self.frame=total,frame
        require(self.period>0 and frame in ('body','world'),'Invalid period or frame')
        self.moving=not plant and any(self.command[2:5])
        self.step=mul(period,self.command)

    @lru_cache(maxsize=256)
    def at(self,r):
        s,sd,sdd=progress(r,self.total)
        T=advance(self.start,self.step,s,self.frame)
        if self.frame=='body':
            w,u=self.step[:3],self.step[3:]
            v=mv(T.R,u)
            a=add(mul(sdd,v),mul(sd*sd,mv(T.R,cross(w,u))))
        else:
            w=mv(tr(T.R),self.step[:3])
            v=self.step[3:]
            a=mul(sdd,v)
        return Body(T.R,T.p,mul(sd,w),mul(sd,v),mul(sdd,w),a)


class PosturePath(SpatialPath):
    """Heading-plane command with independently bounded roll, pitch and rise."""
    def __init__(self,base,posture,plant):
        self.base=base
        self.posture=vector(posture,'roll, pitch and rise')
        require(max(map(abs,self.posture[:2]))<pi/2,'Keep posture targets inside +/-90 degrees')
        self.period,self.total,self.heading=base.period,base.total,base.heading
        self.frame=base.frame
        self.moving=base.moving and not plant
        self.command=getattr(base,'command',None)

    def extra_samples(self,slices):
        return self.base.extra_samples(slices)

    @lru_cache(maxsize=256)
    def at(self,r):
        b=self.base.at(r)
        # Ramp to the posture over cycle 1. On a finite rest-to-rest route,
        # ramp back to level over the last cycle.
        if self.total is not None and r>self.total-1:
            s,d,dd=quintic(max(0.,self.total-r))
            d=-d
        else:
            s,d,dd=quintic(min(1.,max(0.,r)))
        a,beta,h=self.posture
        e=(s*a,s*beta,b.p[2])
        ed=(d*a,d*beta,b.v[2])
        edd=(dd*a,dd*beta,b.a[2])
        w,alpha=euler_kinematics(e,ed,edd)
        return Body(rpy(*e),b.p[:2]+(s*h,),w,b.v[:2]+(d*h,),alpha,b.a[:2]+(dd*h,))


def plan6(twist=None,velocity=None,posture=ZERO,route=None,plant=False,period=6.,
          heading=0.,frame='body',cycles=1,from_rest=False,gait='ripple',**checks):
    """Specify one of a true body twist, a planar drive command, or a route.
    The last two can add a bounded posture target. '--plant' locks all contacts.
    """
    require(sum(x is not None for x in (twist,velocity,route))<=1,'Choose one command source')
    require(type(cycles)==int and cycles>=1,'Use at least one cruise cycle')
    total=cycles+2 if from_rest else None
    if twist is not None:
        require(not any(posture),'Posture targets apply to the heading-plane driver')
        path=TwistPath(twist,period,heading,frame,total,plant)
    else:
        if route is not None:
            require(cycles==1 and not from_rest,'Routes control their own duration')
            base=Route(route,period,frame,heading)
            cycles,from_rest=base.total-2,True
        else:
            base=Constant(ZERO if velocity is None else velocity,period,frame,heading,total)
        path=PosturePath(base,posture,plant)
    result=cycle(gait=gait,stride=(0.,0.),period=period,cycles=cycles,from_rest=from_rest,
                 path=path,**checks)
    gain=period/result.period
    return Drive(path,result,gain,None if path.command is None else mul(gain,path.command))


def stance_rates6(poses,twist,geom=None,mounts=None):
    """Map a body twist to (h_dot,k_dot,a_dot) for each planted leg supplied.
    No ground-height assumption is needed for this instantaneous calculation.
    """
    from spider_math_hip import G,MOUNTS,body_fk,joint_rates
    from rigid import stance_matrix
    from step7 import TOL
    geom=G if geom is None else geom
    mounts=MOUNTS if mounts is None else mounts
    vel=vector(twist,'body twist',6)
    out={}
    for l,q in poses.items():
        m=mounts[l]
        x=body_fk(m,q,geom)
        rhs=mv(stance_matrix(x),vel)
        out[l]=joint_rates(q,rz(-m.alpha,rhs),geom,tol=TOL)
    return out
