"""Step 9. Offline gait planning on level ground. Python 3.6+, standard library.

Angles in radians. Lengths in mm. A prime denotes a derivative with respect to
cycle count r. One time scale converts every rate and acceleration to seconds.
"""
from bisect import bisect_left
from collections import namedtuple
from math import degrees, floor, isfinite, pi, sqrt

from leg_frames import LEGS
from spider_math_hip import (ZERO, WAVE, add, sub, rz, body_fk, fk2, pose_at)
from statics import number, require, vector, TRIPOD_A, TRIPOD_B
from stance import reference, parse, evaluate
from trajectory import (Motion, Frame, joint_motion, scale_frame, scale, spin,
                        quintic, foot_motion, rate_caps)
from workspace import JOINTS

GROUPS = {
    'wave': tuple((l,) for l in WAVE),
    'ripple': (('RF','LM'), ('LF','RR'), ('RM','LR')),
    'tripod': (TRIPOD_A, TRIPOD_B),
}
Timing = namedtuple('Timing','gait groups offset beta width gap')
Cycle = namedtuple('Cycle','timing stride lift requested period bound limiter '
                   'cycles from_rest frames boundary issues unknown uses_mass_model')
EPS = 1e-11


def schedule(gait='wave', duty=None):
    """Every leg swings once. With no duty input the last 10% of a slot is shared."""
    require(gait in GROUPS, 'Choose wave, ripple or tripod')
    groups = GROUPS[gait]
    count = len(groups)
    slot = 1./count
    beta = 1.-.9*slot if duty is None else number(duty, 'duty')
    require(1.-slot-EPS <= beta < 1.-EPS,
            'For {} use 1 - 1/{} <= duty < 1'.format(gait,count))
    if abs(beta - (1.-slot)) < EPS:
        beta, width, gap = 1.-slot, slot, 0.
    else:
        width, gap = 1.-beta, slot-(1.-beta)
    offsets = {l:j/count for j,group in enumerate(groups) for l in group}
    return Timing(gait,groups,offsets,beta,width,gap)


def clock(r, offset, width):
    """Return lift index n, local cycle phase and swing fraction (None in stance)."""
    d = r-offset
    n = floor(d)
    phase = d-n
    if phase >= 1.-EPS:
        n,phase = n+1,0.
    elif phase < EPS:
        phase = 0.
    elif abs(phase-width)<EPS:
        phase = width
    return n,phase,(phase/width if phase<width else None)


def grid(timing, periods, slices):
    """Include every lift, midpoint, touchdown and gap midpoint even for short swings."""
    count = len(timing.groups)
    for j in range(count*periods):
        r0 = j/count
        for i in range(slices):
            yield r0+timing.width*i/slices
        if timing.gap:
            n = max(4,2*(slices//8))
            for i in range(n):
                yield r0+timing.width+timing.gap*i/n
    yield float(periods)


def progress(r, total=None):
    """Integrated chassis speed, first and second r derivatives. Optional ramps."""
    if total is None:
        return r,1.,0.
    if r<=0.:
        return 0.,0.,0.
    if r>=total:
        return float(total-1),0.,0.
    if 1. <= r <= total-1:
        return r-.5,1.,0.
    x = r if r<1. else total-r
    area = x**4*(2.5-3*x+x*x)
    v,a,_ = quintic(x)
    return (area,v,a) if r<1. else (total-1.-area,v,-a)


def chassis(r, stride, total=None):
    """Constant body-frame SE(2) twist per cruise cycle, optionally eased at both ends."""
    z,dz,ddz = progress(r,total)
    origin,psi = pose_at(z,stride)
    v = rz(psi,(stride[0],stride[1],0.))
    w = stride[2]
    a = add(scale(ddz,v),spin(w*dz*dz,v))
    return Motion(origin[:2]+(psi,), scale(dz,v[:2]+(w,)),a[:2]+(w*ddz,))


def world_at(r, nominal, stride, total=None, path=None):
    """Transform one body-fixed nominal position by the chassis at cycle count r."""
    if hasattr(path,"ground_at"):
        return path.ground_at(r,nominal)
    if path is not None:
        x,y,psi = path.at(r).p
        return add((x,y,0.),rz(psi,nominal))
    origin,yaw = pose_at(progress(r,total)[0],stride)
    return add(origin,rz(yaw,nominal))


def touchdown(n,offset,beta,nominal,stride,total=None,path=None):
    """Anchor after swing n. n may be negative for a previous-cycle stance."""
    mid = n+offset+1.-beta/2.
    if total is not None:
        if n<0:
            return world_at(0.,nominal,stride,total,path)
        if n>=total-1:
            mid = total
    return world_at(mid,nominal,stride,total,path)


def foot(r,name,nominal,timing,stride,lift,total=None,path=None):
    """World motion, stance or swing. Derivatives are per cycle until retiming."""
    moving = any(stride) if path is None else path.moving
    if not moving:
        return Motion(world_at(0.,nominal,stride,total,path),ZERO,ZERO)
    offset = timing.offset[name]
    n,_,u = clock(r,offset,timing.width)
    end = touchdown(n,offset,timing.beta,nominal,stride,total,path)
    if u is None or (total is not None and (r>=total or r<0)):
        return Motion(end,ZERO,ZERO)
    start = touchdown(n-1,offset,timing.beta,nominal,stride,total,path)
    return foot_motion(start,end,u,lift,timing.width)


def remaining(group):
    return tuple(l for l in LEGS if l not in group)


def phase_info(r,timing,total=None,standing=False):
    """Return swing legs, optional gap data, and the smaller support just before a switch."""
    if standing:
        return (),None,None
    groups = timing.groups
    g = len(groups)
    j = floor(r*g+EPS*g)
    x = r-j/g
    active = groups[j%g]
    previous = groups[(j-1)%g]
    just_before = None
    if abs(x)<EPS and not timing.gap and not (total is not None and r==0.):
        just_before = remaining(previous)
    if total is not None and r>=total:
        return (),None,just_before
    if x<timing.width-EPS:
        return active,None,just_before
    if not timing.gap:
        raise ValueError('Phase at a contact switch cannot be resolved')
    y = max(0.,min(1., (x-timing.width)/timing.gap))
    following = () if total is not None and j==g*total-1 else groups[(j+1)%g]
    return (), (remaining(active),remaining(following),y), (remaining(active) if y<EPS else None)


def handoff(state, data, limits):
    """Blend two feasible load distributions at the SAME instantaneous pose.

    Each distribution solves force and moment equilibrium on its own subset.
    For any blend, missing loads are zero. A failure of this particular transfer
    rule is flagged separately from infeasibility on all six feet.
    """
    old,new,y = data
    mix = quintic(y)[0]
    active = [(S,c) for S,c in ((old,1.-mix),(new,mix)) if c>0.]
    parts = [(evaluate(state,S,limits),c) for S,c in active]
    valid = all(p['shares'] is not None for p,c in parts)
    if valid:
        shares = {l:sum(c*p['shares'].get(l,0.) for p,c in parts) for l in LEGS}
    if valid and state['gravity'] is not None:
        normal = state['R_WB'][2] if 'R_WB' in state else (0.,0.,1.)
        forces = {l:scale(state['weight']*v,normal) for l,v in shares.items()}
        report = evaluate(state,LEGS,limits,measured=forces)
    else:
        report = evaluate(state,LEGS,limits)
        if valid:
            # This mode has no absolute force or torque model.
            report['shares'] = shares
            report['contact_Nm_per_N_total'] = {
                l:tuple(sum(c*p['contact_Nm_per_N_total'][l][j] for p,c in parts)
                        for j in range(3)) for l in LEGS}
    report['method'] = 'quintic static load transfer'
    if not valid:
        report['issues'].append('Chosen handoff requires an infeasible subset of contacts')
        report['method'] = 'transfer failed, full-contact reference only'
    # Apply margins to the actual available polygon, torque bounds to the blend.
    return report


def reports(p):
    """Include the limiting contact sets at switches, even if the gap vanishes."""
    for f in p.frames:
        yield f.u,f.statics
    for item in p.boundary:
        yield item


def cycle(gait='wave',stride=(30.,0.),turn=0.,period=6.,lift=20.,duty=None,
          cycles=1,from_rest=False,slices=80,model=None,com_xy=None,limits=None,
          speeds=None,accelerations=None,min_sigma=None,min_x=None,
          ankle_margin=None,min_margin=None,path=None):
    """One or more cycles. Optional one-cycle start and one-cycle stop.

    stride is a 2D translation in body axes per cruise cycle integrated with turn.
    The model's angles define a neutral stance. Step 10 may pass a chassis path
    parameterized by cycle count r. A field-oriented cruising window can have
    different joint states a cycle apart. A finite plan must close at rest.
    Speeds and accelerations are absolute joint caps in rad/s and rad/s^2.
    """
    timing = schedule(gait,duty)
    stride = vector(stride,'stride',2)+(number(turn,'turn'),)
    moving = any(stride) if path is None else path.moving
    require(number(period,'period')>0., 'Period must be positive')
    require(number(lift,'lift')>=0 and (lift>0 or not moving),'Moving feet need positive lift')
    require(type(cycles)==int and (cycles>=1 or (path is not None and from_rest and cycles==0)),
            'Choose at least one cruise cycle or a two-cycle maneuver')
    require(type(slices)==int and slices>=8 and slices%2==0,'Use an even number of swing intervals >= 8')
    require(model is None or com_xy is None,'A component model calculates its own COM')
    for v in (min_sigma,min_x,ankle_margin,min_margin):
        require(v is None or number(v,'margin')>=0, 'Margins must be nonnegative')
    speed = rate_caps(speeds,'speed')
    accel = rate_caps(accelerations,'acceleration')
    count = cycles+2 if from_rest else cycles
    total = count if from_rest else None
    initial = parse(model) if model is not None else reference((0.,0.) if com_xy is None else com_xy)
    geom,mounts,prev = initial['geom'],initial['mounts'],initial['poses']
    from leg_guard15 import Guard
    from workspace import hip_caps
    limits=hip_caps(limits)
    guard=Guard(g=geom,mounts=mounts)
    last_frame=None
    home = {l:body_fk(mounts[l],prev[l],geom) for l in LEGS}
    require(max(x[2] for x in home.values())-min(x[2] for x in home.values())<1e-6,
            'All nominal feet must share a level plane')
    for l,(h,k,a) in prev.items():
        require(abs(a)<pi/2 and fk2(k,a,geom)[0]>0,l+' neutral pose outside the home IK branch')
    frames,boundary,issues,unknown = [],[],{},set()
    if not guard.data.verified:
        unknown.add('verified part sizes, pivot positions and tracking errors')
    target = max(initial['target'] or 0., min_margin or 0.)
    for label,value in [('minimum positive support margin',target or None),
                        ('singular-value margin',min_sigma),('outward margin',min_x),
                        ('ankle singularity margin',ankle_margin)]:
        if value is None:
            unknown.add(label)
    for label,caps in [('speed',speed),('acceleration',accel)]:
        missing = [j for j,c in zip(JOINTS,caps) if c is None]
        if missing:
            unknown.add(label+' caps for '+', '.join(missing))
    bound,limiter = 0.,None
    phases=grid(timing,count,slices)
    if path is not None:
        require(path.total==total and path.period==period,'Body path does not match the gait clock')
        # Prefer exact gait events when two subdivisions differ only by roundoff.
        phase_grid=list(phases)
        extra=[]
        for u in sorted(path.extra_samples(slices)):
            k=bisect_left(phase_grid,u)
            if (k<len(phase_grid) and phase_grid[k]-u<EPS) or (k and u-phase_grid[k-1]<EPS):
                continue
            if not extra or u-extra[-1]>EPS:
                extra.append(u)
        phases=sorted(phase_grid+extra)
    for r in phases:
        body = chassis(r,stride,total) if path is None else path.at(r)
        swing,gap,before = phase_info(r,timing,total,not moving)
        legs = {}
        for l in LEGS:
            world = foot(r,l,home[l],timing,stride,lift,total,path)
            try:
                z = joint_motion(l,world,body,prev[l],geom,mounts)
            except ValueError as e:
                raise ValueError('Cycle phase {:.8g}, {}: {}'.format(r,l,e))
            legs[l] = z
            if l not in swing:
                require(world.v==ZERO and world.a==ZERO and abs(world.p[2]-home[l][2])<1e-6,
                        l+' simulated contact is moving or off plane')
            if min_sigma is not None and z.sigma_min<min_sigma-1e-10:
                issues.setdefault(l+' below minimum singular value',r)
            if min_x is not None and z.x_ee<min_x-1e-10:
                issues.setdefault(l+' below minimum x_EE',r)
            if ankle_margin is not None and abs(z.joints.p[2])>pi/2-ankle_margin+1e-12:
                issues.setdefault(l+' inside ankle singularity margin',r)
            for j,joint in enumerate(JOINTS):
                tv = abs(z.joints.v[j])/speed[j] if speed[j] is not None else 0.
                ta = sqrt(abs(z.joints.a[j])/accel[j]) if accel[j] is not None else 0.
                if max(tv,ta)>bound:
                    bound = max(tv,ta)
                    limiter = (l,joint,'speed' if tv>=ta else 'acceleration',r)
        prev = {l:z.joints.p for l,z in legs.items()}
        # Offline pages retain the existing issue report for tighter custom limits.
        try:
            guard.check(last_frame or prev,prev)
        except ValueError as exc:
            raise ValueError('Cycle phase {:.8g} | {}'.format(r,exc))
        last_frame=prev
        if model is None:
            state = dict(initial,poses=prev)
        else:
            angles = {l:list(map(degrees,q)) for l,q in prev.items()}
            state = parse(dict(model,angles_deg=angles))
        if hasattr(body,'configure_statics'):
            body.configure_statics(state)
        state['target'] = target
        checks = []
        if before is not None:
            prior = evaluate(state,before,limits)
            boundary.append((r,prior))
            checks.append(prior)
        rep = handoff(state,gap,limits) if gap else evaluate(state,remaining(swing),limits)
        checks.append(rep)
        for check in checks:
            unknown.update(check['unknown'])
            for msg in check['issues']:
                issues.setdefault(msg,r)
        frames.append(Frame(r,r,body,legs,rep))
    for l in LEGS:
        start = frames[0].legs[l].joints
        end = frames[-1].legs[l].joints
        if from_rest:
            for q in (start,end):
                err = sub(q.p,initial['poses'][l]) if getattr(path,'neutral_endpoints',True) else ()
                require(max(map(abs,err+q.v+q.a))<1e-7,
                        l+' fails rest-to-rest closure')
        elif path is None or path.repeating:
            require(max(abs(v-w) for a,b in zip(start,end) for v,w in zip(a,b))<1.e-6,
                    l+' failed cycle closure, check IK branch or stride')
    planned = max(period,bound)
    require(isfinite(planned),'Nonfinite period')
    frames = [scale_frame(f,planned) for f in frames]
    return Cycle(timing,stride,lift,period,planned,bound,limiter,cycles,from_rest,
                 frames,boundary,sorted((r,why) for why,r in issues.items()),sorted(unknown),
                 model is not None)
