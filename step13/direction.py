"""Velocity to foot trajectories. mm, seconds and radians throughout the Python API.

The three command entries are (translation X, translation Y, yaw rate).
+X forward, +Y left, +yaw counterclockwise from above. No hardware access.
"""
from bisect import bisect_right
from collections import namedtuple
from functools import lru_cache
from math import ceil, hypot, pi, sin

from gait import cycle, chassis, progress
from leg_frames import LEGS
from spider_math_hip import ZERO, add, sub, rz, pose_at, drive
from statics import require, number, vector
from trajectory import Motion, scale, spin, quintic, foot_motion


def axis(value, low, center, high):
    """Normalize a raw axis about its measured center. Preserve device sign."""
    v,lo,c,hi = vector([value,low,center,high],'axis calibration',4)
    require(lo<c<hi,'Axis needs low < center < high')
    return max(-1.,min(1.,(v-c)/(hi-c if v>=c else c-lo)))


def sticks(lx,ly,rx,max_speed,max_turn,dead=.12):
    """Normalized device axes. Right and down positive. Cap translation radially."""
    lx,ly,rx = vector((lx,ly,rx),'stick axes')
    require(max(map(abs,(lx,ly,rx)))<=1,'Stick axes must lie in [-1,1]')
    require(number(max_speed,'max speed')>=0 and number(max_turn,'max turn')>=0,
            'Command limits must be nonnegative')
    require(0<=number(dead,'dead zone')<1,'Use 0 <= dead zone < 1')
    return drive((-ly,-lx),-rx,dead,max_speed,max_turn)


def in_body(cmd,frame,yaw):
    """Rotate only the planar translation into body axes at the current yaw."""
    require(frame in ('world','body'),'Frame must be body or world')
    return rz(-number(yaw,'heading') if frame=='world' else 0.,vector(cmd,'command'))


def slew(previous,requested,dt,max_accel,max_yaw_accel):
    """Bound changes in velocity components expressed in one command frame.

    These are input ramp limits. Check actual accelerations separately, including
    the centripetal term when a body-relative translation follows a turn.
    """
    vx,vy,w=vector(previous,'previous request')
    dx,dy,dw=sub(vector(requested,'new request'),(vx,vy,w))
    require(number(dt,'timestep')>0 and number(max_accel,'acceleration')>0 and
            number(max_yaw_accel,'yaw acceleration')>0,'Ramp parameters must be positive')
    length=hypot(dx,dy)
    k=min(1.,dt*max_accel/length) if length else 1.
    limit=dt*max_yaw_accel
    return vx+k*dx,vy+k*dy,w+min(limit,max(-limit,dw))


def center(cmd):
    """Instantaneous center of rotation in B, or None when yaw rate is zero."""
    x,y,w=vector(cmd,'body command')
    return (-y/w,x/w) if w else None


def point_velocity(cmd,point):
    """Instantaneous velocity in B of a point fixed to the moving chassis."""
    x,y,w=vector(cmd,'body command')
    return add((x,y,0.),spin(w,vector(point,'body point')))


def chord(cmd,nominal,period):
    """Distance between consecutive anchors for a constant body twist.

    Sinc form has a finite, well-conditioned straight-line limit.
    """
    require(number(period,'period')>0,'Period must be positive')
    v=point_velocity(cmd,nominal)
    half=.5*cmd[2]*period
    return period*hypot(*v[:2])*(abs(sin(half)/half) if half else 1.)


def advance(pose,cmd,dt,frame='body'):
    """Exact change of pose over dt with one held command in the specified frame."""
    x,y,yaw = vector(pose,'world pose')
    cmd = vector(cmd,'command')
    dt = number(dt,'time interval')
    require(frame in ('body','world'),'Choose body or world')
    if frame=='body':
        dr,dpsi = pose_at(dt,cmd)
        return add((x,y,yaw+dpsi),rz(yaw,dr))
    return add((x,y,yaw),scale(dt,cmd))


def anchor(pose,nominal):
    x,y,yaw=pose
    return add((x,y,0.),rz(yaw,nominal))


def target_on_lift(pose,cmd,nominal,period,beta,frame='body'):
    """Predict mid-stance under a held command. Latch once, not once per tick."""
    require(number(period,'period')>0 and 0<number(beta,'duty')<1,'Invalid gait timing')
    return anchor(advance(pose,cmd,period*(1.-beta/2.),frame),nominal)


class Contacts:
    """Causal world targets for changing inputs. Caller schedules lift events.

    Each support point is fixed in W. Once lifted, the previous anchor and
    predicted touchdown stay fixed through the entire swing. Update ordered
    timestamps in seconds. Use the offline planner for complete checks.
    """
    def __init__(self,feet):
        require(set(feet)==set(LEGS),'Provide all six initial feet in W')
        self.anchors={l:vector(p,'world foot') for l,p in feet.items()}
        self.air={}
        self.time=None

    def at(self,now):
        now=number(now,'elapsed time')
        require(self.time is None or now>=self.time,'Time went backward')
        self.time=now
        poses={}
        for leg in LEGS:
            if leg in self.air:
                start,T,H,end=self.air[leg]
                if now-start<T-1e-12*T:
                    poses[leg]=foot_motion(self.anchors[leg],end,min(1.,(now-start)/T),H,T)
                    continue
                self.anchors[leg]=end
                del self.air[leg]
            poses[leg]=Motion(self.anchors[leg],ZERO,ZERO)
        return poses

    def lift(self,now,legs,pose,cmd,home,timing,period,height,frame='body'):
        legs=tuple(legs)
        require(any(set(legs)==set(g) and len(legs)==len(g) for g in timing.groups),
                'Use one configured swing group')
        require(number(height,'lift')>0.,'Lift must be positive')
        ends={l:target_on_lift(pose,cmd,home[l],period,timing.beta,frame) for l in legs}
        self.at(now)
        require(not self.air,'Finish the previous swing first')
        self.air={l:(now,period*timing.width,height,ends[l]) for l in legs}
        return ends


class Constant:
    """Analytic planar reference, optional start and stop ramps of one cycle each."""
    def __init__(self,cmd,period,frame='body',heading=0.,total=None):
        self.command=vector(cmd,'command')
        self.period=number(period,'period')
        self.heading=number(heading,'heading')
        require(self.period>0 and frame in ('body','world'),'Invalid period or frame')
        self.frame,self.total=frame,total
        self.stride=scale(period,self.command)
        self.moving=any(self.command)
        self.repeating=(frame=='body' or not cmd[2] or not any(cmd[:2]))

    def extra_samples(self,slices):
        return ()

    def at(self,r):
        """Return (X,Y,yaw) and derivatives per unit cycle count."""
        if self.frame=='body':
            m=chassis(r,self.stride,self.total)
            p=add(rz(self.heading,m.p),(0.,0.,self.heading))
            return Motion(p,rz(self.heading,m.v),rz(self.heading,m.a))
        z,dz,ddz=progress(r,self.total)
        return Motion(add(scale(z,self.stride),(0.,0.,self.heading)),
                      scale(dz,self.stride),scale(ddz,self.stride))


# Eight-point Gauss-Legendre rule on [-1,1], positive nodes and weights.
_QUAD=((.1834346424956498,.3626837833783620),(.5255324099163290,.3137066458778873),
       (.7966664774136267,.2223810344533745),(.9602898564975363,.1012285362903763))


def _area(u):
    return u**4*(2.5-3*u+u*u)


class Route:
    """Known command keyframes (cycle count, vx, vy, omega), at rest at both ends.

    Velocity changes use the Step 8 quintic. All future anchors are found from
    this same reference. A route with an interior pause keeps marching in place.
    """
    repeating=False

    def __init__(self,rows,period,frame='body',heading=0.):
        self.period=number(period,'period')
        require(self.period>0 and frame in ('body','world'),'Invalid period or frame')
        self.heading=number(heading,'heading')
        self.frame=frame
        rows=[vector(row,'route row',4) for row in rows]
        require(len(rows)>=2 and rows[0][0]==0,'Begin the route at cycle 0')
        self.times=[row[0] for row in rows]
        self.total=int(self.times[-1])
        require(self.total>=2 and self.total==self.times[-1],
                'End at a whole cycle count of at least 2')
        require(rows[0][1:]==rows[-1][1:]==ZERO,'Start and end the route at rest')
        require(all(a<b for a,b in zip(self.times,self.times[1:])),'Route times must increase')
        self.commands=[scale(period,row[1:]) for row in rows]
        self.moving=any(any(v) for v in self.commands)
        self.origins=[(0.,0.,self.heading)]
        for j in range(len(rows)-1):
            self.origins.append(self._segment(j,1.).p)
        self.at=lru_cache(maxsize=2048)(self._at)

    def extra_samples(self,slices):
        n=max(8,slices//4)
        return (a+(b-a)*j/n for a,b in zip(self.times,self.times[1:]) for j in range(n))

    def _segment(self,j,u):
        p=self.origins[j]
        h=self.times[j+1]-self.times[j]
        v0=self.commands[j]
        dv=sub(self.commands[j+1],v0)
        s,ds,_=quintic(u)
        vel=add(v0,scale(s,dv))
        acc=scale(ds/h,dv)
        integrated=scale(h,add(scale(u,v0),scale(_area(u),dv)))
        if self.frame=='world':
            return Motion(add(p,integrated),vel,acc)
        yaw=p[2]+integrated[2]
        if not dv[2] and not v0[2]:
            xy=rz(p[2],integrated)
        elif dv==ZERO:
            xy=rz(p[2],pose_at(u*h,v0)[0])
        else:
            # Integrate the rotating translation over short panels. Yaw, velocity
            # and acceleration are analytic even during a steering transition.
            bound=h*max(abs(v0[2]),abs(self.commands[j+1][2]))
            panels=max(2,ceil(bound/(pi/6.)))
            x=y=0.
            for panel in range(panels):
                left=panel/panels
                right=min(u,(panel+1)/panels)
                if left>=right:
                    break
                mid=(left+right)/2
                radius=(right-left)/2
                for node,weight in _QUAD:
                    for r in (mid-radius*node,mid+radius*node):
                        psi=p[2]+h*(v0[2]*r+dv[2]*_area(r))
                        a,b,_=rz(psi,add(v0,scale(quintic(r)[0],dv)))
                        x+=weight*radius*h*a
                        y+=weight*radius*h*b
            xy=(x,y,0.)
        world_v=rz(yaw,vel)
        world_a=add(rz(yaw,acc),spin(vel[2],world_v))
        return Motion((p[0]+xy[0],p[1]+xy[1],yaw),world_v,world_a)

    def _at(self,r):
        if r<=0:
            return Motion(self.origins[0],ZERO,ZERO)
        if r>=self.total:
            return Motion(self.origins[-1],ZERO,ZERO)
        j=bisect_right(self.times,r)-1
        return self._segment(j,(r-self.times[j])/(self.times[j+1]-self.times[j]))


Drive=namedtuple('Drive','path plan scale command')


def plan(cmd=None,period=6.,frame='body',heading=0.,cycles=1,from_rest=False,
         gait='ripple',route=None,**checks):
    """Fixed geometry, common time dilation under any supplied joint limits."""
    if route is not None:
        require(cmd is None and cycles==1 and not from_rest,
                'A route defines its own duration, commands and ramps')
        path=Route(route,period,frame,heading)
        cycles,from_rest=path.total-2,True
        d=ZERO
    else:
        require(type(cycles)==int and cycles>=1,'Use at least one cruise cycle')
        path=Constant(cmd if cmd is not None else ZERO,period,frame,heading,
                      cycles+2 if from_rest else None)
        d=path.stride
    result=cycle(gait=gait,stride=d[:2],turn=d[2],period=period,cycles=cycles,
                 from_rest=from_rest,path=path,**checks)
    gain=period/result.period
    return Drive(path,result,gain,None if route is not None else scale(gain,path.command))


def landings(result):
    """Actual distance in W for each swing in simulated order."""
    opened={}
    for sample in result.plan.frames:
        for l,leg in sample.legs.items():
            if l not in sample.statics['support']:
                opened.setdefault(l,(sample.t,leg.world.p))
            elif l in opened:
                t0,p0=opened.pop(l)
                d=sub(leg.world.p,p0)
                yield (l,t0,sample.t,d[0],d[1],hypot(d[0],d[1]))
