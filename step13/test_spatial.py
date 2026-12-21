"""Offline SE(3) tests, including independent series expansion and derivatives."""
import csv
import os
from math import radians,pi
from random import Random
from tempfile import TemporaryDirectory

from rigid import (Pose,rpy,exp6,hat,adjoint,compose,inverse,advance,matrix,mm,mv,tr,
                   transform,body_point_velocity,mul,I,world_at_origin_to_body,angles)
from spatial import plan6,stance_rates6,target_on_lift
from statics import ZERO,add,sub,body_fk,MOUNTS,LEGS
from direction import plan
from step7 import stance_rates
from test_statics import sample
from stance import parse
from step10_6d import write_csv6
from gait import foot


def run():
    count=[0]
    def check(ok,why='invariant'):
        if not ok:
            raise AssertionError('Spatial test {} failed {}'.format(count[0]+1,why))
        count[0]+=1
    def close(x,y,tol=1.e-8):
        check(len(x)==len(y) and max(abs(a-b) for a,b in zip(x,y))<tol,(x,y))
    def mat(A,B,tol=1.e-9):
        for a,b in zip(A,B):
            close(a,b,tol)
    def reject(fn):
        try:
            fn()
        except ValueError:
            check(True)
            return
        raise AssertionError('Invalid input accepted')

    rng=Random(106)
    def vec(s):
        return tuple(rng.uniform(-s,s) for _ in range(3))
    # Compare exp([V]t) to its direct power series in 4x4 matrices.
    for size in (0.,1.e-11,1.e-6,1.e-3,.1,.9):
        for _ in range(12):
            w,u,t=vec(size),vec(40),rng.uniform(-2,2)
            A=hat(mul(t,w+u))
            term=out=tuple(tuple(float(i==j) for j in range(4)) for i in range(4))
            for k in range(1,40):
                term=tuple(mul(1./k,row) for row in mm(term,A))
                out=tuple(add(a,b) for a,b in zip(out,term))
            E=exp6(w+u,t)
            mat(matrix(E),out)
            mat(mm(E.R,tr(E.R)),I)
            T=Pose(rpy(*vec(.9)),vec(200))
            mat(matrix(compose(T,inverse(T))),matrix(Pose(I,ZERO)))
            sv=mv(adjoint(T),w+u)
            mat(matrix(advance(T,sv,t,'space')),matrix(advance(T,w+u,t)))
            close(world_at_origin_to_body(T.R,mv(T.R,w)+mv(T.R,u)),w+u)
            P=vec(200)
            eps=1.e-5
            x=lambda h:transform(inverse(advance(T,w+u,h)),P)
            close(body_point_velocity(T,w+u,P),mul(.5/eps,sub(x(eps),x(-eps))),2e-7)
    reject(lambda:angles(rpy(0.,pi/2,0.)))
    reject(lambda:exp6((0.,)*5,1.))
    reject(lambda:plan6(twist=(0.,)*6,velocity=ZERO))
    reject(lambda:plan6(posture=(0.,1.,200.),slices=8))
    reject(lambda:plan6(twist=(0,0,0,0,0,float('nan'))))
    # Exact reduction to Step 10. Compare speeds and accelerations of all 18
    # joints, the moving mounts and the world contacts on the same time grid.
    for frame in ('body','world'):
        for vy,w in [(0.,0.),(0.,radians(1.)),(-1.5,-.013)]:
            cmd=5.,vy,w
            six=0.,0.,w,5.,vy,0.
            opts=dict(period=6.,frame=frame,slices=12,heading=.35 if vy else 0.,
                      from_rest=bool(vy))
            a=plan(cmd,**opts).plan
            b=plan6(twist=six,**opts).plan
            c=plan6(velocity=cmd,**opts).plan
            check(len(a.frames)==len(b.frames)==len(c.frames))
            for old,f,g in zip(a.frames,b.frames,c.frames):
                ref=old.body
                for z in (f,g):
                    close(ref.p,z.body.p[:2]+(angles(z.body.R)[2],))
                    close(ref.v,z.body.v[:2]+(z.body.w[2],))
                    close(ref.a,z.body.a[:2]+(z.body.alpha[2],))
                    check(abs(old.statics['margin_mm']-z.statics['margin_mm'])<1.e-7)
                    for l in LEGS:
                        for tag in ('world','mount','joints'):
                            x,y=getattr(old.legs[l],tag),getattr(z.legs[l],tag)
                            close(x.p+x.v+x.a,y.p+y.v+y.a)
            q={l:f.legs[l].joints.p for l in LEGS}
            p=stance_rates(q,cmd)
            rates=stance_rates6(q,six)
            for l in LEGS:
                close(p[l],rates[l])
    # Verify new cases with both FK and differential IK.
    twist=(.007,-.005,.016,4.,1.,.5)
    target=(.052,-.023,5.)
    m=sample()
    cases=[dict(twist=twist),dict(twist=twist,frame='world',heading=.4,from_rest=True),
           dict(velocity=(3.,-.6,.014),posture=target,from_rest=True),
           dict(posture=target),dict(twist=twist,plant=True,period=1.),
           dict(route=[(0,0,0,0),(.8,3,-1,.02),(2.,0,0,0)],posture=target)]
    for opts in cases:
        d=plan6(model=m,slices=12,**opts)
        p=d.plan
        check(not p.issues,p.issues)
        init={l:body_fk(MOUNTS[l],ZERO) for l in LEGS}
        prev=None
        for f in p.frames:
            s=f.statics
            close(s['force_checks']['residual_N'],ZERO)
            close(s['force_checks']['residual_Nm'],ZERO)
            planted=s['support']
            rates=stance_rates6({l:f.legs[l].joints.p for l in planted},f.body.twist)
            for l in LEGS:
                z=f.legs[l]
                close(transform(f.body.T,body_fk(MOUNTS[l],z.joints.p)),z.world.p)
                if l in planted:
                    close(z.joints.v,rates[l])
                    close(z.world.v+z.world.a,ZERO+ZERO)
                    check(abs(z.world.p[2]-init[l][2])<1.e-8)
                    if prev and l in prev.statics['support']:
                        close(z.world.p,prev.legs[l].world.p)
                if not d.path.moving:
                    close(z.world.p,init[l])
            prev=f
        # Gravity as dU/dq with orientation held fixed.
        f=p.frames[len(p.frames)//3]
        q={l:f.legs[l].joints.p for l in LEGS}
        def energy(leg,j,h):
            z=parse(m)
            z['poses']=q.copy()
            z['poses'][leg]=tuple(x+(h if j==k else 0.) for k,x in enumerate(q[leg]))
            from statics import link_centers,in_body
            offsets=[m[item]['center_mm'] for item in ('hip','upper','lower')]
            y=z['poses'][leg]
            pts=link_centers(y,offsets)
            return .001*z['g']*sum(mass*transform(f.body.T,in_body(MOUNTS[leg],y[0],pt))[2]
                                     for mass,pt in zip(z['masses'],pts))
        h=1.e-5
        for leg in LEGS:
            grad=tuple((energy(leg,i,h)-energy(leg,i,-h))/(2*h) for i in range(3))
            close(grad,f.statics['gravity_Nm'][leg])
        # Independent derivatives from world positions and position-only IK.
        from spider_math_hip import body_ik
        for r in (.078,.164,.27,.405,.826):
            path=d.path
            def joint_at(x,l):
                body=path.at(x)
                world=foot(x,l,init[l],p.timing,p.stride,p.lift,path.total,path)
                return body_ik(MOUNTS[l],transform(inverse(body.T),world.p))
            from trajectory import joint_motion
            for l in LEGS:
                w0=foot(r,l,init[l],p.timing,p.stride,p.lift,path.total,path)
                z=joint_motion(l,w0,path.at(r),ZERO,parse(m)['geom'],MOUNTS)
                a,b,c=[joint_at(r+y,l) for y in (-h,0.,h)]
                close(z.joints.v,mul(.5/h,sub(c,a)),1.e-6)
                close(z.joints.a,mul(1./h**2,add(sub(a,b),sub(c,b))),5.e-5)
    # +roll increases left height, hence more negative left foot Z in B.
    d=plan6(posture=(radians(3),0.,0.),slices=12)
    z=d.plan.frames[-1].legs
    check(z['LM'].joints.p[1]<0.<z['RM'].joints.p[1])
    close(z['LM'].world.p,init['LM'])
    raised=plan6(posture=(0.,0.,4.),slices=12)
    for l,z in raised.plan.frames[-1].legs.items():
        check(abs(z.mount.p[2]-init[l][2]+4.)<1e-9)
    fast=plan6(twist=twist,slices=12)
    slow=plan6(twist=twist,slices=12,speeds=(None,None,.25))
    check(0.<slow.scale<1.)
    for a,b in zip(fast.plan.frames,slow.plan.frames):
        close(a.body.p,b.body.p)
        close(mul(slow.scale,a.body.twist),b.body.twist)
        for l in LEGS:
            check(abs(b.legs[l].joints.v[2])<=.25+1.e-10)
            close(a.legs[l].joints.p,b.legs[l].joints.p)
    expected=target_on_lift(fast.path.start,twist,init['LM'],6.,.7)
    close(expected,next(f.legs['LM'].world.p for f in fast.plan.frames if f.u>.3))
    with TemporaryDirectory() as where:
        path=os.path.join(where,'test.csv')
        write_csv6(slow,path)
        with open(path) as f:
            rows=list(csv.reader(f))
        check(len(rows)==1+len(slow.plan.frames)*6)
        check(all(len(row)==len(rows[0]) for row in rows))
        check(len(set(rows[0]))==len(rows[0]))
        flagged=plan6(twist=twist,slices=12,min_margin=1000.)
        check(bool(flagged.plan.issues))
        reject(lambda:write_csv6(flagged,path))
    print('Step 10 SE(3) passed {} checks.'.format(count[0]))


def run_all():
    import test_step7,test_statics,test_trajectory,test_gait,test_direction
    test_step7.run_tests()
    test_statics.run()
    test_trajectory.run()
    test_gait.run()
    test_direction.run()
    run()


if __name__=='__main__':
    run()
