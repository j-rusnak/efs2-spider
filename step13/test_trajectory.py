"""Offline analytical identities and independent position-difference checks."""
import csv
from math import degrees, radians, pi
import os
import random
from tempfile import TemporaryDirectory
from trajectory import (foot_motion, lift_shape, quintic, cubic, plan,
                        chassis_motion, bias_acceleration, mount_motion,
                        joint_motion, scale, Motion)
from spider_math_hip import (G, MOUNTS, ZERO, add, sub, rz, body_fk, body_ik,
                             matvec, jacobian, to_mount, smooth, swing)
from leg_frames import LEGS
from workspace import estimates
from test_statics import sample
from step8 import write_csv


def run():
    count=[0]
    def check(ok,label):
        if not ok:
            raise AssertionError(label)
        count[0]+=1
    def near(a,b,eps=1e-8):
        check(len(a)==len(b) and max(abs(x-y) for x,y in zip(a,b))<eps,(a,b))
    def rejects(fn):
        try:
            fn()
        except (ValueError,FileExistsError):
            check(True,'rejected')
            return
        raise AssertionError('Expected a blocked input')

    for u in (0.,1.):
        near(cubic(u),(u,0.,6.-12*u))
        near(quintic(u),(u,0.,0.))
        near(lift_shape(u),ZERO)
    near(quintic(.5),(.5,1.875,0.))
    near(lift_shape(.5),(1.,0.,-24.))
    for i in range(51):
        u=i/50.
        near((quintic(u)[0]+quintic(1-u)[0],lift_shape(u)[0]-lift_shape(1-u)[0]),(1.,0.))
    near(foot_motion((5.,2.,-8.),(45.,2.,-8.),.5,20.,2.).a,(0.,0.,-120.))
    rejects(lambda:foot_motion(ZERO,ZERO,1.01,0.))
    for kw in (dict(height=-1.),dict(duration=0.),dict(samples=2),dict(leg='R'),
               dict(accelerations=[0,1,1]),dict(speeds=[1,None,float('nan')]),
               dict(move=(1.,2.),outward=3.),dict(outward=100.),
               dict(model=sample(),com_xy=(1.,0.)),dict(body_delta=(0.,0.,float('inf')))):
        rejects(lambda:plan(**dict(dict(samples=11),**kw)))
    # The portion Jdot qdot can be verified without any inverse kinematics.
    rng=random.Random(891)
    worst_bias=0.
    for geom in (G,G._replace(dy=0.),G._replace(dy=8.)):
        for _ in range(90):
            q=tuple(rng.uniform(-2.,2.) for _ in range(3))
            v=tuple(rng.uniform(-1.5,1.5) for _ in range(3))
            eps=1e-5
            hi=matvec(jacobian(add(q,scale(eps,v)),geom),v)
            lo=matvec(jacobian(sub(q,scale(eps,v)),geom),v)
            num=scale(.5/eps,sub(hi,lo))
            bias=bias_acceleration(q,v,geom)
            worst_bias=max(worst_bias,max(map(abs,sub(num,bias))))
            near(num,bias,1e-6)

    # Use independent IK at five close times, based on positions alone.
    worst_v=worst_a=0.
    for i in range(216):
        name=LEGS[i%6]
        m=MOUNTS[name]
        start=body_fk(m,ZERO)
        step=tuple(rng.uniform(-20.,20.) for _ in range(2))+(0.,)
        end=add(start,step)
        height=rng.uniform(4.,38.)
        bd=(rng.uniform(-12.,12.),rng.uniform(-12.,12.),rng.uniform(-.08,.08))
        u,T=rng.uniform(.006,.994),rng.uniform(.4,3.)
        free=(i//6)%2
        def positions(s):
            pw=swing(start,end,s,height) if free else start
            dx,dy,yaw=scale(smooth(s),bd)
            pb=rz(-yaw,sub(pw,(dx,dy,0.)))
            return pw,to_mount(m,pb),body_ik(m,pb)
        w=foot_motion(start,end,u,height,T) if free else Motion(start,ZERO,ZERO)
        leg=joint_motion(name,w,chassis_motion(bd,u,T),ZERO,G,MOUNTS)
        eps=.0006
        samples=[positions(u+j*eps) for j in (-2,-1,0,1,2)]
        for data,analytic in zip(zip(*samples),(w,leg.mount,leg.joints)):
            near(data[2],analytic.p)
            def finite_diff(weights,order):
                return tuple(sum(a*b for a,b in zip(weights,col))/(12*(eps*T)**order)
                             for col in zip(*data))
            v=finite_diff((1,-8,0,8,-1),1)
            a=finite_diff((-1,16,-30,16,-1),2)
            near(v,analytic.v,1e-6)
            near(a,analytic.a,2e-5)
            if analytic is leg.joints:
                worst_v=max(worst_v,max(map(abs,sub(v,analytic.v))))
                worst_a=max(worst_a,max(map(abs,sub(a,analytic.a))))

    p=plan(samples=101,limits=estimates())
    check(not p.issues,'basic swing')
    start=p.frames[0].legs['RM'].mount.p
    for f in p.frames:
        s=f.legs['RM']
        check(abs(s.joints.p[0])<1e-12,'hip remains still')
        check('RM' not in f.statics['support'],'swing unloaded')
        check(abs(sum(f.statics['shares'].values())-1)<1e-9,'balance')
        check(f.statics['hold_Nm'] is None,'mass model missing')
        for name in LEGS:
            if name!='RM':
                near(f.legs[name].joints.p,ZERO)
                near(f.legs[name].world.v,ZERO)
        if f.u in (0.,1.):
            near(s.joints.v,ZERO)
            near(s.joints.a,ZERO)
    apex=p.frames[50].legs['RM']
    near(apex.mount.p,add(start,(15.,0.,20.)))
    near(apex.mount.v,(56.25,0.,0.))
    near(apex.mount.a,(0.,0.,-480.))
    high=plan(height=60.,limits=estimates(),samples=101)
    check(any('below lower' in e for _,e in high.issues),'intermediate limit')
    angles=[degrees(f.legs['RM'].joints.p[2]) for f in high.frames]
    check(min(angles[0],angles[50],angles[-1])>-30 and min(angles)<-30.79,'apex alone misses it')
    for kw in (dict(min_sigma=100.),dict(min_x=160.),dict(ankle_margin=1.4),
               dict(min_margin=170.),dict(com_xy=(0.,-190.)),dict(height=0.)):
        check(plan(samples=11,**kw).issues,'constraint '+str(kw))
    # Changing the clock leaves geometry unchanged and scales derivatives.
    args=dict(samples=60,leg='LF',body_delta=(9.,3.,.04),move=(30.,4.))
    base=plan(**args)
    slow=plan(speeds=(.1,.3,None),accelerations=(.2,None,.6),**args)
    check(slow.duration>1. and len(slow.frames)==61,'retiming and apex insertion')
    for f,b in zip(slow.frames,base.frames):
        for l in LEGS:
            a0,b0=f.legs[l].joints,b.legs[l].joints
            near(a0.p,b0.p)
            near(scale(slow.duration,a0.v),b0.v)
            near(scale(slow.duration**2,a0.a),b0.a)
            check(abs(a0.v[0])<=.10000001 and abs(a0.v[1])<=.30000001 and
                  abs(a0.a[0])<=.20000001 and abs(a0.a[2])<=.60000001,'supplied caps')
            if l!='LF':
                near(f.legs[l].world.p,base.frames[0].legs[l].world.p)
        near(f.legs['RM'].world.v,ZERO)
    check(any(abs(v)>1e-5 for v in slow.frames[30].legs['RM'].mount.v),'planted in W, moving in L')
    acc=plan(samples=31,accelerations=(None,.1,None))
    check(acc.limiter[2]=='acceleration' and acc.duration>1.,'acceleration retime')
    model=sample()
    original=list(model['angles_deg']['RM'])
    full=plan(samples=21,model=model)
    check(model['angles_deg']['RM']==original,'no side effects')
    check(full.frames[0].statics['com_B_mm']!=full.frames[10].statics['com_B_mm'],'moving COM')
    static=full.frames[10].statics
    near(static['gravity_Nm']['RM'],static['hold_Nm']['RM'])
    check(set(full.transfers['after']['support'])==set(LEGS),'support after touchdown')
    model['usable_torque_Nm']=[.01,.01,.01]
    limited=plan(samples=7,model=model)
    check(any('torque' in e for _,e in limited.issues),'torques')
    model=sample()
    model['angles_deg']['RM']=[4.,12.,0.]
    rejects(lambda:plan(samples=11,model=model))
    model=sample()
    model['angles_deg']['RM']=[179.,0.,0.]
    # Keep the +/-pi branch test on the unconstrained IK functions. The
    # physical gait planner must now refuse this synthetic 179 degree hip.
    rejects(lambda:plan(model=model,samples=13,move=(-10.,0.)))
    from trajectory import sample_unit
    q=dict.fromkeys(LEGS,ZERO)
    q['RM']=(179.*pi/180.,0.,0.)
    feet={l:body_fk(MOUNTS[l],q[l]) for l in LEGS}
    for n in range(13):
        _,parts=sample_unit(n/12.,'RM',feet,add(feet['RM'],(-10.,0.,0.)),20.,ZERO,q,G,MOUNTS)
        q={l:parts[l].joints.p for l in LEGS}
        check(abs(q['RM'][0]-pi)<.2,'wrap continuity')
    with TemporaryDirectory() as folder:
        path=os.path.join(folder,'test.csv')
        rejects(lambda:write_csv(high,path))
        check(not os.path.exists(path),'no invalid CSV')
        write_csv(p,path)
        rejects(lambda:write_csv(p,path))
        with open(path,newline='',encoding='utf-8') as src:
            rows=list(csv.DictReader(src))
        check(len(rows)==6*len(p.frames),'6 rows per phase')
        check(all(not row['static_k_Nm'] and None not in row for row in rows),'blank unknowns')
    print('Passed {} Step 8 checks. Max differences in Jdot qdot, qdot and qddot '
          '= {:.3g} mm/s^2, {:.3g} rad/s, {:.3g} rad/s^2.'.format(
              count[0],worst_bias,worst_v,worst_a))


if __name__=='__main__':
    run()
