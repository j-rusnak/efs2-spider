"""Step 11 offline tests with deterministic IMU, motion, contact and bus fixtures."""
from math import cos,sin,degrees,radians,pi
from random import Random
from tempfile import TemporaryDirectory
import csv
import os
import struct

from attitude11 import (Raw,ASCALE,GSCALE,calibrate,Observer,read_raw,write_raw,weight,
                        rotation,pair_mount,raw_units,force_angles,dR,norm)
from balance11 import control,targets,preview,support_height,height_rate
from simulate11 import simulate,replay,virtual_sample,write_output
from imu_log11 import opened,unpack14
from rigid import Pose,mv,mm,tr,transform,angles,mul,I,ZERO,rpy,sub,add,dot,advance
from statics import cross
from spatial import stance_rates6
from spider_math_hip import body_fk,body_ik,MOUNTS
from leg_frames import home_targets,LEGS
from trajectory import Motion
from workspace import estimates


def run():
    count=[0]
    def check(p,why='test'):
        if not p:
            raise AssertionError('Failure at {} {}'.format(count[0]+1,why))
        count[0]+=1
    def near(a,b,tol=1.e-9):
        check(abs(a-b)<tol,(a,b))
    def close(a,b,tol=1.e-9):
        check(len(a)==len(b) and max(abs(x-y) for x,y in zip(a,b))<tol,(a,b))
    def mat(A,B,tol=1.e-9):
        for a,b in zip(A,B):
            close(a,b,tol)
    def reject(fn):
        try:
            fn()
        except ValueError:
            check(True)
        else:
            raise AssertionError('Invalid input accepted')
    rng=Random(1106)
    def vec(m):
        return tuple(rng.uniform(-m,m) for _ in range(3))
    for ar in ASCALE:
        for gr in GSCALE:
            s=Raw(0.,(int(ASCALE[ar]),0,0),(123,-456,0),ar,gr)
            a,w=raw_units(s)
            close(a,(1,0,0))
            close(w,(radians(123/GSCALE[gr]),radians(-456/GSCALE[gr]),0))
    a,w=raw_units(Raw(0,(16384,4096,-1024),(0,0,0),2,250),(.5,.25,0),(2.,1.,2.))
    close(a,(1.,0.,-.125))
    reject(lambda:raw_units(Raw(0,(32767,0,0),(0,0,0),2,250)))
    reject(lambda:rotation((I[0],I[1],mul(-1.,I[2]))))
    reject(lambda:pair_mount(I[2],I[2]))
    reject(lambda:force_angles(ZERO))
    reject(lambda:control(rpy(pi,0.,0.)))
    near(weight(1.04,.05,.15),1.)
    near(weight(.9,.05,.15),.5)
    near(weight(0.,.05,.15),0.)
    for _ in range(100):
        # Recover a random IMU mounting without knowing the exact positive elevation.
        C=rpy(*vec(3.))
        b=rng.uniform(.14,.8)
        mat(pair_mount(C[2],mv(tr(C),(sin(b),0.,cos(b)))),C)
        phi,theta,yaw=vec(.45)
        R=rpy(phi,theta,yaw)
        close(force_angles(R[2]),(phi,theta))
        other=rpy(phi,theta,yaw+1.3)
        close(R[2],other[2])
        ctl=control(R,wd=(0.,0.,.73),kt=1.8,cap=.15)
        close(control(other,kt=1.8,cap=.15).correction,ctl.correction)
        near(dot(ctl.correction,R[2]),0.)
        near(dot(ctl.omega,R[2]),.73)
        check(norm(ctl.correction)<=.15+1.e-9)
        # First variation of the true tilt cost for pure feedback.
        R1=mm(R,dR(ctl.correction,.01))
        check(R1[2][2]>R[2][2])
        wd=vec(.3)
        close(control(R,R,wd).omega,wd)
        close(control(R,velocity_W=(2,1,0),height_rate=3).twist[3:],mv(tr(R),(2,1,3)))
    # One small positive roll must produce corrective negative rotation.
    s=control(rpy(.05,0.,0.),kt=1.)
    close(s.correction,(-sin(.05),0.,0.))
    check(control(rpy(0.,-.05,0.)).correction[1]>0.)
    R=rpy(.12,-.21,.5)
    logs=[virtual_sample(i*.01,R,ZERO) for i in range(201)]
    cal=calibrate(logs)
    close(cal.bias,tuple(radians(v/131.) for v in (41,-63,92)))
    obs=Observer(cal,heading=.5)
    mat(obs.R,R,6.e-5)
    reject(lambda:calibrate(logs[:3]))
    reject(lambda:calibrate(logs[:-1]+[logs[-1]._replace(gyro=(2000,0,0))]))
    reject(lambda:calibrate(logs[:-1]+[logs[-1]._replace(accel=(0,0,0))]))
    reject(lambda:obs.step(logs[-1]))
    reject(lambda:obs.step(logs[-1]._replace(t=3.)))
    reject(lambda:obs.step(logs[-1]._replace(t=2.01,ar=4)))
    # Test both signs of an imposed tilt estimation error plus an unknown heading.
    for sign in (-1.,1.):
        obs=Observer(cal,heading=.5)
        obs.R=rpy(.12+sign*.1,-.21+sign*.1,.15)
        start=norm(sub(obs.R[2],R[2]))
        for j in range(1,301):
            fix=obs.step(virtual_sample(2.+j*.01,R,ZERO))
        check(norm(sub(fix.R[2],R[2]))<start*.005)
        check(abs(angles(fix.R)[2]-.5)>.15)
    # Simultaneous 3D rotation, nonuniform time steps and nontrivial mount.
    M=rpy(-.37,.2,.9)
    startR=rpy(.02,.06,-.2)
    records=[virtual_sample(i*.01,startR,ZERO,M) for i in range(201)]
    obs=Observer(calibrate(records),M,-.2)
    truth=startR
    now=2.
    for i in range(500):
        dt=rng.uniform(.006,.014)
        now+=dt
        rate=(.21*cos(i/80.),-.11*sin(i/110.),.3)
        truth=mm(truth,dR(rate,dt))
        fix=obs.step(virtual_sample(now,truth,rate,M))
        mat(fix.R,truth,.0004)
        mat(mm(fix.R,tr(fix.R)),I)
        near(dot(cross(fix.R[0],fix.R[1]),fix.R[2]),1.)
    # Zero force and a large transient skip gravity corrections.
    skip=obs.step(Raw(now+.01,(0,0,0),(41,-63,92),2,250))
    near(skip.trust,0.)
    mat(skip.R,truth,.0004)
    level=simulate(limits=estimates())
    check(level.rows[0].cmd.angle>radians(5.))
    check(level.rows[100].cmd.angle<radians(.7))
    check(level.rows[-1].cmd.angle<radians(.01))
    home=home_targets()
    for row in level.rows:
        near(dot(row.cmd.correction,row.fix.R[2]),0.)
        check(set(row.support)==set(LEGS))
        for l in LEGS:
            close(mv(row.fix.R,body_fk(MOUNTS[l],row.joints.angles[l])),home[l],1.e-6)
    for row in level.rows[:-1:10]:
        future=advance(Pose(row.fix.R,ZERO),row.cmd.twist,.01)
        for l in LEGS:
            close(transform(future,body_fk(MOUNTS[l],row.next_ik[l])),home[l],1.e-6)
    raw=level.raw
    result=replay(raw)
    for a,b in zip(result.rows,level.rows):
        mat(a.fix.R,b.fix.R)
        close(a.cmd.correction,b.cmd.correction)
    # A logged yaw-rate bias remains visible, exactly as predicted at finite resolution.
    drift=simulate('drift',duration=10.)
    near(degrees(angles(drift.rows[-1].fix.R)[2]),10.*13./131.)
    near(drift.rows[-1].cmd.angle,0.)
    pulse=simulate('pulse')
    check(sum(row.fix.trust==0 for row in pulse.rows)==25)
    check(max(row.cmd.angle for row in pulse.rows)<1.e-10)
    walk=simulate('walk',limits=estimates())
    check(max(row.cmd.angle for row in walk.rows)>radians(3))
    check(walk.rows[800].cmd.angle<radians(.1))
    check(abs(degrees(angles(walk.rows[-1].fix.R)[2])-12.)<.1)
    check(min(row.margin for row in walk.rows)>80.)
    check(set(len(row.support) for row in walk.rows)=={4,6})
    for row in walk.rows[::6]:
        # Compare the analytical contact map to existing Step 10 stance rates.
        q={l:row.joints.angles[l] for l in row.support}
        for l,v in stance_rates6(q,row.cmd.twist).items():
            close(v,row.joints.rates[l])
        near(dot(row.cmd.correction,row.fix.R[2]),0.)
    pose=simulate(start=(.03,-.03),desired=(.012,.017),mount=M,hz=50.)
    check(pose.rows[-1].cmd.angle<radians(.01))
    reject(lambda:simulate(start=(.3,.2),limits=estimates(),duration=.1))
    reject(lambda:simulate(min_sigma=500.,duration=.1))
    reject(lambda:simulate(speeds=(.0001,.0001,.0001),duration=.1))
    # Test height with one raised foothold, unknown contacts omitted.
    feet={l:(x,y,z+(8 if l=='LM' else 0.)) for l,(x,y,z) in home.items()}
    R=rpy(.025,.031,-.01)
    q={l:body_ik(MOUNTS[l],mv(tr(R),sub(p,(1.,2.,4.)))) for l,p in feet.items()}
    zs={l:feet[l][2] for l in ['LM','RF','RR']}
    close(support_height(R,q,zs), (4.,0.))
    close(support_height(R,q,zs,{'LM':.7,'RF':.2,'RR':.1}),(4.,0.))
    near(height_rate(5.,0.,2.,6.),6.)
    reject(lambda:support_height(R,q,{}))
    reject(lambda:support_height(R,q,zs,{l:0. for l in zs}))
    # Offsets in the level demonstration change the anchored height for
    # that leg only. They do not rotate the floor with the chassis.
    offsets=(0.,0.,8.,0.,0.,0.)
    bump=simulate(duration=.2,ground_offsets=offsets,limits=estimates())
    for row in bump.rows:
        for l in LEGS:
            close(mv(row.fix.R,body_fk(MOUNTS[l],row.joints.angles[l])),feet[l],1.e-6)
    reject(lambda:simulate(case='walk',ground_offsets=offsets))
    # Confirm that preview handles a swing as well as fixed points.
    moving={l:Motion(p,ZERO,ZERO) for l,p in home.items()}
    moving['LF']=Motion(add(home['LF'],(2.,1.,4.)),(3.,0.,1.),ZERO)
    T=Pose(I,ZERO)
    Tf,x=preview(T,(.01,.02,.03,1.,-.4,.2),.01,moving)
    for l in LEGS:
        close(transform(Tf,body_fk(MOUNTS[l],x.angles[l])),moving[l].p)
    with TemporaryDirectory() as root:
        f=os.path.join(root,'raw.csv')
        with open(f,'x',newline='') as fp:
            write_raw(fp,raw)
        check(list(read_raw(f))==raw)
        for i,trial in enumerate([level,result]):
            csvfile=os.path.join(root,'out'+str(i)+'.csv')
            write_output(trial,csvfile)
            with open(csvfile,newline='') as fp:
                rows=list(csv.reader(fp))
            check(len(rows)==len(trial.rows)+1)
            check(len(set(rows[0]))==len(rows[0]))
            check(all(len(row)==len(rows[0]) for row in rows))
    # Sensor register decoding, ID guard, optional wake and restoration.
    data=struct.pack('>7h',16384,1,-2,45,-1,2,-3)
    check(unpack14(data,0.,2,250)==Raw(0.,(16384,1,-2),(-1,2,-3),2,250))
    reject(lambda:unpack14(data[:-1],0.,2,250))
    class Bus:
        def __init__(self):
            self.mem={0x75:0x68,0x6b:0x40,0x6c:0,0x1c:8,0x1b:16,0x1a:3,0x19:9}
            self.writes=[]
        def read_byte_data(self,addr,reg):
            check(addr==0x69)
            return self.mem[reg]
        def write_byte_data(self,addr,reg,value):
            self.writes.append((addr,reg,value))
            self.mem[reg]=value
    fake=Bus()
    def use(wake=False,fail=False):
        with opened(fake,0x69,100.,wake) as scales:
            check(scales==(4,1000))
            if fail:
                raise ValueError('simulated read interruption')
    reject(use)
    check(not fake.writes)
    reject(lambda:use(True,True))
    check(fake.writes==[(0x69,0x6b,0),(0x69,0x6b,0x40)])
    fake.mem[0x75]=0
    reject(lambda:use(True))
    check(len(fake.writes)==2)
    print('Step 11 passed {} offline checks.'.format(count[0]))


if __name__=='__main__':
    run()
