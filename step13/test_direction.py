"""Offline checks of velocity plans. Standard library, no evdev required."""
from collections import namedtuple
from math import radians, pi, sin, cos, hypot
from random import Random
from direction import (ZERO, LEGS, axis, sticks, in_body, slew, advance, center, point_velocity,
                       target_on_lift, Contacts, Constant, Route, plan, anchor, chord, landings)
from gait import schedule, cycle
from leg_frames import home_targets
from spider_math_hip import sub, add, rz, planted_velocity
from step10 import pad_axes
from workspace import estimates
from test_statics import sample


def run():
    count=[0]
    def check(ok,why='check'):
        if not ok:
            raise AssertionError((count[0],why))
        count[0]+=1
    def near(a,b,tol=1e-8):
        check(abs(a-b)<tol,(a,b,tol))
    def close(a,b,tol=1e-8):
        check(len(a)==len(b) and max(abs(x-y) for x,y in zip(a,b))<tol,(a,b,tol))
    def reject(func):
        try:
            func()
        except ValueError:
            check(True)
            return
        raise AssertionError('Invalid input not rejected')
    for raw,norm in [(-10,-1),(0,-1),(60,-.5),(120,0),(180,.5),(240,1),(300,1)]:
        near(axis(raw,0,120,240),norm)
    close(sticks(0,-1,-1,10,.2),(10,0,.2))
    close(sticks(-1,0,1,10,.2),(0,10,-.2))
    close(sticks(.06,.06,.119,10,.2),ZERO)
    close(sticks(0,-.56,0,10,.2),(5.,0.,0.))
    close(sticks(-1,-1,0,10,.2),(10/2**.5,10/2**.5,0.))
    close(in_body((5,0,.5),'world',pi/2),(0,-5,.5))
    close(slew(ZERO,(3,4,-4),.25,2,1),(.3,.4,-.25))
    close(slew((1,2,3),(1,2,3),.25,1,1),(1,2,3))
    Info=namedtuple('Info','value min max')
    class Pad:
        def absinfo(self,c):
            return Info([130,0,255][c],0,255)
    class Legacy:
        def capabilities(self,absinfo):
            return {3:[(i,Pad().absinfo(i)) for i in range(3)]}
    for dev in [Pad(),Legacy()]:
        close(pad_axes(dev,[0,1,2],[130,120,128]),(0,-1,1))
        close(pad_axes(dev,[0,1,2]),(2.5/127.5,-1,1))
    reject(lambda:axis(1,1,1,3))
    reject(lambda:sticks(0,2,0,2,.1))
    reject(lambda:sticks(0,0,0,2,.1,dead=1))
    reject(lambda:in_body(ZERO,'field',1))
    reject(lambda:slew(ZERO,ZERO,-1,2,3))
    reject(lambda:plan((0,0,float('nan'))))
    reject(lambda:plan((1000,0,0),slices=8))
    reject(lambda:plan((1,0,0),route=[(0,0,0,0),(2,0,0,0)]))
    reject(lambda:Route([(0,0,0,0),(0,0,0,0),(2,0,0,0)],4))
    reject(lambda:Route([(0,0,0,0),(2,1,0,0)],4))

    # Independent rotation about an instantaneous center and two-half-steps test.
    home=home_targets()
    rng=Random(5201)
    check(center((2,3,0)) is None)
    close(advance((1,2,pi/2),(3,4,0),2),(-7,8,pi/2))
    close(advance(ZERO,(2,1,1e-13),3),(6,3,3e-13))
    for m in range(100):
        vx,vy=rng.uniform(-5,5),rng.uniform(-6,6)
        w=rng.choice([-1,1])*rng.uniform(.002,.3)
        q=(vx,vy,w)
        d=rng.uniform(.02,3)
        x,y,yaw=(rng.uniform(-8,8),rng.uniform(-8,8),rng.uniform(-pi,pi))
        a=x,y,yaw
        c=center(q)+(0.,)
        close(point_velocity(q,c),ZERO)
        b=advance(a,q,d)
        close(anchor(a,c),anchor(b,c))
        close(advance(advance(a,q,d/2),q,d/2),b)
        close(advance(b,q,-d),a)
        close(advance(a,q,d,'world'),(x+vx*d,y+vy*d,yaw+w*d))
        for leg in LEGS:
            p=home[leg]
            r=hypot(p[0]-c[0],p[1]-c[1])
            near(chord(q,p,d),2*r*abs(sin(w*d/2)))
            diff=sub(anchor(b,p),anchor(a,p))
            near(chord(q,p,d),hypot(*diff[:2]))
            s=advance(a,q,1.e-5)
            sr=advance(a,q,-1.e-5)
            def planted(pose):
                return rz(-pose[2],sub(anchor(a,p),(pose[0],pose[1],0.)))
            numeric=[u/2.e-5 for u in sub(planted(s),planted(sr))]
            close(numeric,planted_velocity(p,q),1e-6)

    # Compare all Step 9 outputs under the exact same body-frame input.
    cmd=(5.,0.,radians(1))
    for g in ['wave','ripple','tripod']:
        d=plan(cmd,gait=g,slices=12,limits=estimates())
        old=cycle(g,stride=(30,0),turn=radians(6),slices=12,limits=estimates())
        check(not d.plan.issues,d.plan.issues)
        check(len(old.frames)==len(d.plan.frames))
        for f,z in zip(d.plan.frames,old.frames):
            close(f.body.p,z.body.p)
            near(f.statics['margin_mm'],z.statics['margin_mm'])
            for leg in LEGS:
                close(f.legs[leg].world.p,z.legs[leg].world.p)
                close(f.legs[leg].joints.p,z.legs[leg].joints.p)
        closed=list(landings(d))
        check(len(closed)==6)
        for l,t0,t1,dx,dy,D in closed:
            near(D,chord(cmd,home[l],6))
        close(d.plan.frames[-1].body.p,(29.945198921123986,1.5693613756450295,radians(6)))

    # Arbitrary heading, direction, turn in place, stationary command and retiming.
    for q in [(3.,-2.,0.),(0.,0.,.02),cmd,ZERO]:
        for frame in ('world','body'):
            d=plan(q,frame=frame,heading=.68,slices=12,cycles=2)
            last=d.plan.frames[-1]
            close(last.body.p,advance((0,0,.68),q,12,frame))
            if not any(q):
                check(all(len(f.statics['support'])==6 for f in d.plan.frames))
            if frame=='world':
                for f in d.plan.frames:
                    close(f.body.v,q)
                    close(f.body.a,ZERO)
            if q==cmd and frame=='world':
                check(not d.path.repeating)
                # Translation is fixed in W while the robot turns. A single
                # joint can return to approximately its initial angle by symmetry.
                check(max(abs(dx) for l in LEGS for dx in sub(d.plan.frames[0].legs[l].joints.p,
                                                              last.legs[l].joints.p))>1e-4)
                for f in (d.plan.frames[0],last):
                    for l in LEGS:
                        phase0=d.plan.timing.offset[l]
                        mid=f.t+6.*(phase0-.70/2.)
                        pose=advance((0,0,.68),cmd,mid,'world')
                        close(f.legs[l].world.p,anchor(pose,home[l]))
    for frame in ('world','body'):
        slow=plan(cmd,frame=frame,heading=1.,slices=12,speeds=[.2,.2,.2],from_rest=True)
        check(0<slow.scale<1)
        close(slow.command,[v*slow.scale for v in cmd])
        close(slow.plan.frames[-1].body.p,advance((0,0,1.),cmd,12,frame))
        near(max(abs(v) for f in slow.plan.frames for l in f.legs.values() for v in l.joints.v),.2)
        for l in LEGS:
            for f in (slow.plan.frames[0],slow.plan.frames[-1]):
                close(f.legs[l].joints.p+f.legs[l].joints.v+f.legs[l].joints.a,ZERO*3)
    check(plan(cmd,slices=8,min_margin=130.).plan.issues)
    check(plan(cmd,slices=8,min_sigma=100.).plan.issues)
    check(plan(cmd,slices=8,model=sample()).plan.uses_mass_model)

    # Keep contact anchors and endpoints through command changes.
    a=Contacts(home)
    timing=schedule('ripple')
    ends=a.lift(0.,timing.groups[0],ZERO,cmd,home,timing,6.,20.)
    reject(lambda:a.lift(.1,timing.groups[1],ZERO,cmd,home,timing,6.,20.))
    for t in (.1,.4,.9,1.3,1.8,2.):
        current=a.at(t)
        for leg in LEGS:
            if leg not in ends:
                close(current[leg].p,home[leg])
                close(current[leg].v+current[leg].a,ZERO+ZERO)
            else:
                if t==.9:
                    near(current[leg].p[2],home[leg][2]+20)
                if t>=1.8:
                    close(current[leg].p,ends[leg])
                    close(current[leg].v+current[leg].a,ZERO+ZERO)
    reject(lambda:a.at(1.))
    a.lift(2.,timing.groups[1],advance(ZERO,cmd,2.),(0.,4.,-.02),home,timing,6.,20.)
    current=a.at(2.8)
    for leg in ends:
        close(current[leg].p,ends[leg])
        close(ends[leg],anchor(advance(ZERO,cmd,3.9),home[leg]))

    # Independent midpoint integration of a known time-varying command.
    rows=[(0.,0.,0.,0.),(.66,3.,2.,.07),(1.31,-2.,4.,-.04),(2.,0.,0.,0.)]
    for frame in ('body','world'):
        ref=Route(rows,6,frame,.4)
        x,y,psi=0.,0.,.4
        for left,right in zip(rows,rows[1:]):
            n=1800
            dt=(right[0]-left[0])*6/n
            for i in range(n):
                t=(i+.5)/n
                f=10*t**3-15*t**4+6*t**5
                vx,vy,w=[v+(z-v)*f for v,z in zip(left[1:],right[1:])]
                turn=psi+dt*w/2 if frame=='body' else 0.
                x+=dt*(vx*cos(turn)-vy*sin(turn))
                y+=dt*(vx*sin(turn)+vy*cos(turn))
                psi+=dt*w
            close(ref.at(right[0]).p,(x,y,psi),1e-6)
        path=plan(route=rows,frame=frame,heading=.4,slices=12)
        check(not path.plan.issues,path.plan.issues)
        prior=None
        for f in path.plan.frames:
            if prior:
                check(f.t-prior.t>1e-8)
                for l in set(f.statics['support']).intersection(prior.statics['support']):
                    close(f.legs[l].world.p,prior.legs[l].world.p)
            prior=f
        for j in range(1,80):
            r=j/40.
            h=1.e-5
            left=ref.at(r-h)
            right=ref.at(r+h)
            for p,v in [(0,1),(1,2)]:
                close([v0/(2*h) for v0 in sub(right[p],left[p])],ref.at(r)[v],1e-6)
        # A ramp, one cruise and a stop are the same as a preset constant plan.
        path=Route([(0,*ZERO),(1,*cmd),(2,*cmd),(3,*ZERO)],6.,frame,1.)
        ref=Constant(cmd,6.,frame,1.,3)
        for j in range(37):
            for a,b in zip(path.at(j/12),ref.at(j/12)):
                close(a,b)
    print('Step 10: {} command and motion checks passed.'.format(count[0]))


if __name__=='__main__':
    run()
