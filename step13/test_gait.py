"""Tests of gait timing, independent world contacts, derivatives and refusals."""
import csv
import os
from math import degrees, hypot, radians
from itertools import combinations
from tempfile import TemporaryDirectory
from gait import (GROUPS, LEGS, ZERO, schedule, clock, phase_info, foot, chassis,
                  progress, cycle, reports, sub, rz)
from leg_frames import home_targets
from step9 import write_csv, stats
from test_statics import sample
from workspace import estimates, shared_limits
from spider_math_hip import body_ik, MOUNTS, gait_frame


def direct_margin(groups,nominal):
    """Independent exact interval endpoints for the default constant forward case.

    Over one fixed-contact interval the COM travels on a straight line. Each
    signed edge clearance is affine. Enumerate supporting lines at both ends.
    """
    g=len(groups)
    beta=1.-.9/g
    offsets={l:j/g for j,group in enumerate(groups) for l in group}
    result=float('inf')
    for j in range(g):
        times=(j/g,(j+.9)/g,(j+1)/g)
        for i in range(2):
            begin,end=times[i],times[i+1]
            mid=(begin+end)/2.
            contacts=[l for l in LEGS if i==1 or l not in groups[j]]
            td={l:offsets[l]+.9/g-(offsets[l]+.9/g>mid) for l in contacts}
            for r in (begin,end):
                points=[(nominal[l][0]+30*(td[l]+beta/2-r),nominal[l][1]) for l in contacts]
                for (x,y),(u,v) in combinations(points,2):
                    dx,dy=u-x,v-y
                    sides=[dx*(b-y)-dy*(a-x) for a,b in points]
                    if min(sides)<-1e-9 and max(sides)>1e-9:
                        continue
                    sign=1 if min(sides)>=-1e-9 else -1
                    result=min(result,sign*(x*v-u*y)/hypot(dx,dy))
    return result


def run():
    n=[0]
    def check(ok,why='gait invariant'):
        if not ok:
            raise AssertionError((n[0],why))
        n[0]+=1
    def near(x,y,tol=1e-7):
        check(abs(x-y)<tol,(x,y,tol))
    def close(a,b,tol=1e-7):
        check(len(a)==len(b) and max(abs(x-y) for x,y in zip(a,b))<tol,(a,b,tol))
    def reject(fn):
        try:
            fn()
        except (ValueError,FileExistsError):
            check(True)
            return
        raise AssertionError('Expected rejection')

    nominal=home_targets()
    for name in ('wave','ripple','tripod'):
        tm=schedule(name)
        g=len(tm.groups)
        check(sorted(l for group in tm.groups for l in group)==sorted(LEGS))
        near(tm.width+tm.gap,1./g)
        near(tm.beta+tm.width,1.)
        reject(lambda:schedule(name,1-1./g-1e-5))
        for beta in (tm.beta,1.-1./g,1.-.43/g):
            s=schedule(name,beta)
            for j in range(g):
                r=j/g
                check(phase_info(r,s)[0]==s.groups[j])
                check(phase_info(r+s.width/2,s)[0]==s.groups[j])
                touch=phase_info(r+s.width,s)
                check(touch[0]==(() if s.gap else s.groups[(j+1)%g]))
                check(set(touch[2])==set(LEGS)-set(s.groups[j]))
                for l in s.groups[j]:
                    near(clock(r,s.offset[l],s.width)[2],0.)
                    near(clock(r+s.width/2,s.offset[l],s.width)[2],.5)
                    check(clock(r+s.width,s.offset[l],s.width)[2] is None)
                    lift=foot(r,l,nominal[l],s,(30,0,0),20)
                    land=foot(r+s.width,l,nominal[l],s,(30,0,0),20)
                    close(sub(land.p,lift.p),(30.,0.,0.))
                    near(foot(r+s.width/2,l,nominal[l],s,(30,0,0),20).p[2]-lift.p[2],20.)
                    for m in (lift,land):
                        close(m.v+m.a,ZERO+ZERO)
                    close(land.p,foot(r+1.,l,nominal[l],s,(30,0,0),20).p)
                    close(land.p,foot(r+s.width+.3*s.beta,l,nominal[l],s,(30,0,0),20).p)
        p=cycle(name,slices=16,limits=estimates())
        check(not p.issues,p.issues)
        check(len(p.boundary)==g)
        near(stats(p)[1]['margin_mm'],direct_margin(tm.groups,nominal))
        for f in p.frames:
            for l,leg in f.legs.items():
                if l in f.statics['support']:
                    close(leg.world.v+leg.world.a,ZERO+ZERO)
                    near(leg.world.p[2],nominal[l][2])
        for r,rep in reports(p):
            shares=rep['shares']
            near(sum(shares.values()),1.)
            check(all(x>=0 for x in shares.values()))
            for j in (0,1):
                near(sum(v*rep['feet_B_mm'][l][j] for l,v in shares.items()),0.)
        # Legacy pose-only gait for wave and tripod offers an independent check.
        if name!='ripple':
            for i in range(93):
                r=(i+.191)/93
                d=(22.,-6.,.08)
                old=gait_frame(r,1.,tm.beta,14.,d,gait=name)
                check(set(old.stance)==set(LEGS)-set(phase_info(r,tm)[0]))
                for l in LEGS:
                    close(old.world[l],foot(r,l,nominal[l],tm,d,14.).p)
        # Check turning, force and moment equilibrium, including handoffs.
        path=cycle(name,stride=(18.,-5.),turn=.07,from_rest=True,slices=8,
                   model=sample(),limits=estimates())
        check(not path.issues,path.issues)
        near(path.frames[-1].body.p[2],.14)
        for f in (path.frames[0],path.frames[-1]):
            close(f.body.v+f.body.a,ZERO+ZERO)
            for leg in f.legs.values():
                close(leg.joints.p+leg.joints.v+leg.joints.a,ZERO*3)
        for r,rep in reports(path):
            fc=rep['force_checks']
            check(not fc['issues'])
            close(fc['residual_N']+fc['residual_Nm'],ZERO+ZERO)
        # Numerical q derivatives come from positions and a separate IK call.
        d=(18.,-5.,.07)
        def ik(r,l):
            x,y,psi=chassis(r,d,3).p
            world=foot(r,l,nominal[l],tm,d,20.,3).p
            local=rz(-psi,sub(world,(x,y,0.)))
            return body_ik(MOUNTS[l],local)
        for f in path.frames[1:-1:3]:
            r=f.u
            if min(abs(r*g-round(r*g)),abs((r-tm.width)*g-round((r-tm.width)*g)))<.001:
                continue
            h=1e-4
            for l in LEGS:
                data=[ik(r+j*h,l) for j in (-2,-1,0,1,2)]
                dt=h*path.period
                q=f.legs[l].joints
                close(q.p,data[2])
                close(q.v,[(a-8*b+8*d-e)/(12*dt) for a,b,c,d,e in zip(*data)],1e-7)
                close(q.a,[(-a+16*b-30*c+16*d-e)/(12*dt**2) for a,b,c,d,e in zip(*data)],1e-6)
        p0=cycle(name,duty=1.-1./g,slices=8)
        check(not p0.issues)
        check(len(p0.boundary)==g+1)
        check(all(len(f.statics['support'])==6-6//g for f in p0.frames))
        # One clock for every leg. A longer period halves rates and quarters accelerations.
        q1=cycle(name,period=1.,slices=8)
        q2=cycle(name,period=2.,slices=8)
        for a,b in zip(q1.frames,q2.frames):
            for l in LEGS:
                qa,qb=a.legs[l].joints,b.legs[l].joints
                close(qa.p,qb.p)
                close(qa.v,[2*x for x in qb.v])
                close(qa.a,[4*x for x in qb.a])
        speed=(.3,.4,.2)
        accel=(.3,.5,.6)
        for v,a in [(speed,None),(None,accel),(speed,accel)]:
            rt=cycle(name,period=.5,slices=8,speeds=v,accelerations=a)
            check(rt.period>.5)
            largest=0.
            for row in rt.frames:
                for leg in row.legs.values():
                    if v:
                        largest=max(largest,max(abs(x)/c for x,c in zip(leg.joints.v,v)))
                    if a:
                        largest=max(largest,max(abs(x)/c for x,c in zip(leg.joints.a,a)))
            near(largest,1.)

    for x,y in [(0.,0.),(1.,.5),(3.,2.5),(4.,3.)]:
        near(progress(x,4)[0],y)
    with TemporaryDirectory() as dest:
        path=os.path.join(dest,'cycle.csv')
        q=cycle('ripple',slices=8,turn=.1,cycles=2)
        write_csv(q,path)
        reject(lambda:write_csv(q,path))
        with open(path,encoding='utf-8') as f:
            rows=list(csv.DictReader(f))
        check(len(rows)==6*len(q.frames))
        check(all(x['Fz_N']=='' and x['static_h_Nm']=='' and None not in x for x in rows))
        check(all((x['role']=='swing')==bool(x['swing_u']) for x in rows))
        fail=cycle('tripod',slices=8,min_margin=100)
        check(bool(fail.issues))
        reject(lambda:write_csv(fail,os.path.join(dest,'bad.csv')))
    no=cycle(stride=(0,0),slices=8)
    for f in no.frames:
        check(len(f.statics['support'])==6)
        for l in LEGS:
            close(f.legs[l].world.p,nominal[l])
    for kw in (dict(gait='other'),dict(duty=1.),dict(period=0.),dict(lift=0.),
               dict(stride=(1000,0)),dict(cycles=0),dict(ankle_margin=-.1),
               dict(speeds=[0,None,None]),dict(turn=float('nan')),dict(slices=9),
               dict(com_xy=(0.,0.),model=sample())):
        reject(lambda:cycle(**dict(dict(slices=8),**kw)))
    m=sample()
    m['usable_torque_Nm']=[.01,.01,.01]
    for kw in (dict(com_xy=(140.,0.)),dict(min_x=150.),dict(min_sigma=200.),
               dict(ankle_margin=1.5),dict(model=m),dict(lift=50.,limits=estimates()),
               dict(limits=shared_limits(-.001,.001,None,None,None,None))):
        p=cycle('tripod',slices=8,**kw)
        check(bool(p.issues),kw)
    print('Step 9: {} gait checks passed.'.format(n[0]))


if __name__=='__main__':
    run()
