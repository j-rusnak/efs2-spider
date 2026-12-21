"""Planar and 3D rigid-body math in Modern Robotics order. Pure Python 3.6+.

Pose.R maps B to W. Pose.p is the origin of B in W. Twists have angular
components first, radians and mm. Twist functions use the named frame origin.
"""
from collections import namedtuple
from math import sqrt, cos, sin, atan2, hypot
from spider_math_hip import add, sub, dot, ZERO, attitude
from statics import number, require, vector, cross

Pose = namedtuple('Pose', 'R p')
I = ((1.,0.,0.), (0.,1.,0.), (0.,0.,1.))
HOME = Pose(I,ZERO)


def mul(k,v):
    return tuple(k*x for x in v)


def tr(R):
    return tuple(zip(*R))


def mv(R,v):
    return tuple(dot(row,v) for row in R)


def mm(R,Q):
    cols = tr(Q)
    return tuple(tuple(dot(row,c) for c in cols) for row in R)


def skew(v):
    x,y,z = v
    return ((0.,-z,y),(z,0.,-x),(-y,x,0.))


def rpy(phi,theta,psi):
    """Active ZYX orientation, Rz(psi) Ry(theta) Rx(phi)."""
    return attitude(phi,theta,psi)


def angles(R):
    """Display only. At vertical body X the ground heading is undefined."""
    d=hypot(R[0][0],R[1][0])
    require(d>1.e-10,'Vertical body X. Ground heading and ZYX angles are undefined.')
    return atan2(R[2][1],R[2][2]),atan2(-R[2][0],d),atan2(R[1][0],R[0][0])


def euler_kinematics(q,qd,qdd=ZERO):
    """Convert ZYX angle rates and second derivatives to omega_B and alpha_B."""
    phi,theta,_=q
    f,t,y=qd
    ff,tt,yy=qdd
    cf,sf=cos(phi),sin(phi)
    ct,st=cos(theta),sin(theta)
    w=(f-y*st, t*cf+y*sf*ct, -t*sf+y*cf*ct)
    alpha=(ff-yy*st-y*t*ct,
           tt*cf-t*f*sf+yy*sf*ct+y*(f*cf*ct-t*sf*st),
           -tt*sf-t*f*cf+yy*cf*ct-y*(f*sf*ct+t*cf*st))
    return w,alpha


def transform(T,x):
    return add(T.p,mv(T.R,x))


def inverse(T):
    Q=tr(T.R)
    return Pose(Q,mul(-1.,mv(Q,T.p)))


def compose(A,B):
    return Pose(mm(A.R,B.R),transform(A,B.p))


def matrix(T):
    return tuple(row+(d,) for row,d in zip(T.R,T.p))+((0.,0.,0.,1.),)


def hat(V):
    w=vector(V,'twist',6)
    return tuple(row+(d,) for row,d in zip(skew(w[:3]),w[3:]))+((0.,)*4,)


def adjoint(T):
    R=T.R
    lower=mm(skew(T.p),R)
    return tuple(row+ZERO for row in R)+tuple(a+b for a,b in zip(lower,R))


def exp6(V,dt=1.):
    """exp([V] dt). Stable through zero angular velocity, negative dt allowed."""
    x=mul(number(dt,'step time'),vector(V,'twist',6))
    w,u=x[:3],x[3:]
    z=dot(w,w)
    # Coefficients of Rodrigues and the translation integral.
    if z<1.e-4:
        s=1.-z*(1./6-z*(1./120-z/5040))
        c=.5-z*(1./24-z*(1./720-z/40320))
        b=1./6-z*(1./120-z*(1./5040-z/362880))
    else:
        a=sqrt(z)
        s=sin(a)/a
        c=2.*sin(a*.5)**2/z
        b=(1.-s)/z
    A=skew(w)
    AA=mm(A,A)
    R=tuple(add(row,add(mul(s,l),mul(c,q))) for row,l,q in zip(I,A,AA))
    p=add(u,add(mul(c,mv(A,u)),mul(b,mv(AA,u))))
    return Pose(R,p)


def advance(T,V,dt,frame='body'):
    """Body twist, true space twist, or world axes at the moving origin.

    World mode holds the angular velocity and dr/dt in W constant. In space
    mode the linear part is the velocity field at the fixed W origin.
    """
    require(frame in ('body','world','space'),'Use body, world or space')
    D=exp6(V,dt)
    if frame=='body':
        return compose(T,D)
    if frame=='space':
        return compose(D,T)
    return Pose(mm(D.R,T.R),add(T.p,mul(dt,V[3:])))


def world_at_origin_to_body(R,cmd):
    """Same physical point for both velocities, so only rotate components."""
    v=vector(cmd,'world command',6)
    Q=tr(R)
    return mv(Q,v[:3])+mv(Q,v[3:])


def stance_matrix(x):
    """3x6 matrix relating the chassis twist to a planted point's B velocity."""
    return tuple(row+mul(-1.,basis) for row,basis in zip(skew(x),I))


def body_point_velocity(T,V,foot_W,vfoot_W=ZERO):
    x=mv(tr(T.R),sub(foot_W,T.p))
    return add(mv(tr(T.R),vfoot_W),mv(stance_matrix(x),V))
