"""Step 8. Analytic rest-to-rest swing with a planar moving chassis.

Python API units: mm, seconds, radians, kg, N and N m. The world axes
coincide with body axes at lift-off. Every force is ON a foot. Offline only.
"""
from collections import namedtuple
from math import sin, cos, sqrt, pi, isfinite, radians, degrees

from spider_math_hip import (G, ZERO, add, sub, rz, wrap, body_fk, fk2, smooth,
                             swing, joint_rates)
from leg_frames import LEGS
from statics import require, vector, number
from workspace import assess, JOINTS
from step7 import analyze, TOL
from stance import evaluate, parse, reference

Motion = namedtuple('Motion', 'p v a')
Leg = namedtuple('Leg', 'world mount joints sigma_min x_ee')
Frame = namedtuple('Frame', 'u t body legs statics')
Plan = namedtuple('Plan', 'leg delta height body_delta requested duration time_floor '
                         'limiter frames issues unknown transfers uses_mass_model')


def scale(k, v):
    return tuple(k*x for x in v)


def check_phase(u):
    require(0 <= u <= 1, 'Normalized time must be in [0,1]')


def cubic(u):
    """Position, first and second phase derivatives for the cubic comparison."""
    check_phase(u)
    return (u*u*(3-2*u), 6*u*(1-u), 6-12*u)


def quintic(u):
    """s, ds/du, d2s/du2. The Step 7 position implementation is reused."""
    check_phase(u)
    b = u*(1-u)
    return smooth(u), 30*b*b, 60*b*(1-2*u)


def lift_shape(u):
    """Unit height, first and second derivatives with respect to phase u."""
    check_phase(u)
    b = u*(1-u)
    return 64*b**3, 192*b*b*(1-2*u), 384*b*(1-5*b)


def retime(motion, T):
    """Scale a unit-duration motion onto a clock of length T."""
    require(isfinite(T) and T > 0, 'Duration must be positive and finite')
    if hasattr(motion,"retime"):
        return motion.retime(T)
    return Motion(motion.p, scale(1/T, motion.v), scale((1/T)**2, motion.a))


def foot_motion(start, end, u, H, T=1.):
    """Ground-frame swing. H is height above the interpolated baseline."""
    start = vector(start, 'start')
    end = vector(end, 'end')
    require(isfinite(H) and H >= 0, 'Lift height must be finite and nonnegative')
    _, ds, dds = quintic(u)
    _, db, ddb = lift_shape(u)
    d = sub(end, start)
    return retime(Motion(swing(start, end, u, H),
                         add(scale(ds, d), (0., 0., H*db)),
                         add(scale(dds, d), (0., 0., H*ddb))), T)


def chassis_motion(delta, u, T=1.):
    """Body X, Y and yaw in W. Components here are mm, mm, rad."""
    return retime(Motion(*(scale(f, delta) for f in quintic(u))), T)


def spin(w, p):
    return -w*p[1], w*p[0], 0.


def mount_motion(world, body, m):
    """Differentiate p_B = R(-yaw)(p_W - r_W) twice, then remove mount."""
    if hasattr(body,"mount_motion"):
        return body.mount_motion(world,m)
    x, y, yaw = body.p
    dx, dy, w = body.v
    ddx, ddy, dw = body.a
    pb = rz(-yaw, sub(world.p, (x,y,0.)))
    vb = sub(rz(-yaw, sub(world.v, (dx,dy,0.))), spin(w,pb))
    ab = rz(-yaw, sub(world.a, (ddx,ddy,0.)))
    ab = sub(sub(sub(ab, spin(2*w,vb)), spin(dw,pb)), spin(w,spin(w,pb)))
    return Motion(rz(-m.alpha, sub(pb,m[:3])), rz(-m.alpha,vb), rz(-m.alpha,ab))


def bias_acceleration(q, qd, geom=G):
    """Jdot(q,qd) qd in fixed L, exact for the whiteboard geometry."""
    h,k,a = q
    hd,kd,ad = qd
    chi, cd = k+a, kd+ad
    x,_ = fk2(k,a,geom)
    xd = -geom.L1*sin(k)*kd + geom.L2*cos(chi)*cd
    bx = -geom.L1*cos(k)*kd**2 - geom.L2*sin(chi)*cd**2 - x*hd**2
    by = 2*hd*xd - geom.dy*hd**2
    bz = -geom.L1*sin(k)*kd**2 + geom.L2*cos(chi)*cd**2
    return rz(h, (bx,by,bz))


def joint_motion(name, world, body, previous, geom, mounts):
    """Position IK and two linear solves. Fail on wrong branch or singularity."""
    m = mounts[name]
    local = mount_motion(world,body,m)
    target = add(m[:3],rz(m.alpha,local.p))
    test = assess(name,target,{},geom,mounts)
    require(not test.problems, ', '.join(test.problems))
    # Continuous h,k across the atan2 cut. The ankle stays on the home branch.
    q = tuple(old + wrap(new-old) for new,old in zip(test.q[:2],previous[:2]))+(test.q[2],)
    data = analyze(q,geom)
    require(not data['inverse_blocks'], ', '.join(data['inverse_blocks']))
    qd = joint_rates(q,local.v,geom,tol=TOL)
    qdd = joint_rates(q,sub(local.a,bias_acceleration(q,qd,geom)),geom,tol=TOL)
    require(all(isfinite(x) for x in q+qd+qdd), 'Non-finite joint result')
    return Leg(world,local,Motion(q,qd,qdd),data['sv'][-1],data['x'])


def sample_unit(u, leg, anchors, end, height, body_delta, previous, geom, mounts):
    """A single unit-duration sample. Planted feet stay fixed in W."""
    body = chassis_motion(body_delta,u)
    states = {}
    for name in LEGS:
        world = (foot_motion(anchors[name],end,u,height) if name==leg
                 else Motion(anchors[name],ZERO,ZERO))
        try:
            states[name] = joint_motion(name,world,body,previous[name],geom,mounts)
        except ValueError as exc:
            raise ValueError('u={:.6f}, {}: {}'.format(u,name,exc))
    return body,states


def scale_frame(f, duration):
    legs = {l:Leg(retime(v.world,duration),retime(v.mount,duration),
                  retime(v.joints,duration),v.sigma_min,v.x_ee) for l,v in f.legs.items()}
    return Frame(f.u, f.u*duration, retime(f.body,duration), legs, f.statics)


def rate_caps(values, label):
    if values is None:
        return (None,)*3
    require(len(values)==3,label+' needs h, k, a')
    for v in values:
        require(v is None or number(v,label)>0,label+' must be positive')
    return tuple(values)


def plan(leg='RM', move=None, outward=None, height=20., duration=1.,
         samples=401, body_delta=ZERO, model=None, com_xy=None, limits=None,
         speeds=None, accelerations=None, min_sigma=None, min_x=None,
         ankle_margin=None, min_margin=None):
    """Construct one swing and check six legs at each phase.

    move is (DX,DY) in the initial body/world axes. outward is a signed
    displacement parallel to the selected leg's initial rotating +x axis.
    body_delta=(DX,DY,yaw) follows a synchronized quintic. Set measured caps
    in rad/s and rad/s^2. T grows uniformly if the supplied caps require it.
    """
    require(leg in LEGS,'Choose one of '+', '.join(LEGS))
    require(not (move is not None and outward is not None),'Choose either move or outward')
    require(type(samples)==int and samples>=3,'Use at least three time samples')
    require(number(height,'lift')>=0, 'Lift cannot be negative')
    require(number(duration,'duration')>0, 'Duration must be positive')
    body_delta=vector(body_delta,'body displacement')
    require(model is None or com_xy is None,'The component model determines the COM')
    for v in (min_sigma,min_x,ankle_margin,min_margin):
        require(v is None or number(v,'margin')>=0, 'Margins must be nonnegative')
    speed=rate_caps(speeds,'Speed limit')
    accel=rate_caps(accelerations,'Acceleration limit')
    start=(parse(model) if model is not None else
           reference((0.,0.) if com_xy is None else com_xy))
    geom,mounts=start['geom'],start['mounts']
    from leg_guard15 import Guard
    from workspace import hip_caps
    limits=hip_caps(limits)
    guard=Guard(g=geom,mounts=mounts)
    previous=start['poses']
    anchors={l:body_fk(mounts[l],previous[l],geom) for l in LEGS}
    require(max(p[2] for p in anchors.values())-min(p[2] for p in anchors.values())<1e-6,
            'All six initial feet must share a level contact plane')
    for l,(_,k,a) in previous.items():
        require(abs(a)<pi/2 and fk2(k,a,geom)[0]>0, l+' starts outside the home IK branch')
    if move is None:
        d=30. if outward is None else number(outward,'outward')
        delta=rz(mounts[leg].alpha+previous[leg][0],(d,0.,0.))
    else:
        delta=vector(move,'horizontal displacement',2)+(0.,)
    end=add(anchors[leg],delta)
    supports=tuple(l for l in LEGS if l!=leg)
    unknown=set()
    if not guard.data.verified:
        unknown.add('verified part sizes, pivot positions and tracking errors')
    problems={}
    transfers={}
    if height==0 and (delta[0] or delta[1]):
        problems['No ground clearance during horizontal swing']=0.
    for label,caps in [('speed',speed),('acceleration',accel)]:
        missing=[j for j,c in zip(JOINTS,caps) if c is None]
        if missing:
            unknown.add(label+' caps for '+', '.join(missing))
    for label,value in [('singular-value margin',min_sigma),('outward margin',min_x),
                        ('ankle singularity margin',ankle_margin)]:
        if value is None:
            unknown.add(label)
    target=max(start['target'] or 0.,min_margin or 0.)
    if min_margin is None and start['target'] is None:
        unknown.add('minimum positive support margin')
    # Include the exact apex even when the requested grid has even length.
    phases=sorted(set([i/(samples-1) for i in range(samples)]+[.5]))
    frames=[]
    floor,limiter=0.,None
    for u in phases:
        body,states=sample_unit(u,leg,anchors,end,height,body_delta,previous,geom,mounts)
        poses={n:s.joints.p for n,s in states.items()}
        for l,s in states.items():
            if u==0:
                require(max(map(abs,sub(poses[l],previous[l])))<1e-7,
                        l+' initial pose was not recovered on the selected IK branch')
            if min_sigma is not None and s.sigma_min<min_sigma-1e-10:
                problems.setdefault(l+' below minimum singular value',u)
            if min_x is not None and s.x_ee<min_x-1e-10:
                problems.setdefault(l+' below minimum x_EE',u)
            if ankle_margin is not None and abs(poses[l][2])>pi/2-ankle_margin+1e-12:
                problems.setdefault(l+' inside ankle singularity margin',u)
            for j,joint in enumerate(JOINTS):
                tv=abs(s.joints.v[j])/speed[j] if speed[j] is not None else 0.
                ta=sqrt(abs(s.joints.a[j])/accel[j]) if accel[j] is not None else 0.
                if max(tv,ta)>floor:
                    floor=max(tv,ta)
                    limiter=(l,joint,'speed' if tv>=ta else 'acceleration',u)
        try:
            guard.check(previous,poses)
        except ValueError as exc:
            raise ValueError('Swing phase {:.8g} | {}'.format(u,exc))
        previous=poses
        if model is None:
            state=dict(start,poses=poses)
        else:
            # Recalculate all centers and gravity loads, including the lifted leg.
            state=parse(dict(model,angles_deg={l:list(map(degrees,q)) for l,q in poses.items()}))
        state['target']=target
        report=evaluate(state,supports,limits)
        unknown.update(report['unknown'])
        for why in report['issues']:
            problems.setdefault(why,u)
        if u in (0.,1.):
            # Separate all-feet static snapshots before unloading and after reloading.
            full=evaluate(state,LEGS,limits)
            label='before' if u==0 else 'after'
            transfers[label]=full
            for why in full['issues']:
                problems.setdefault(label+' transfer: '+why,u)
        frames.append(Frame(u,u,body,states,report))
    T=max(duration,floor)
    require(isfinite(T),'Non-finite duration')
    actual=[scale_frame(f,T) for f in frames]
    return Plan(leg,delta,height,body_delta,duration,T,floor,limiter,actual,
                sorted((u,msg) for msg,u in problems.items()),sorted(unknown),
                transfers,model is not None)
