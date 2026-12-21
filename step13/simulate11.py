"""Reproducible kinematic simulations and offline IMU log analysis."""
import csv
from collections import namedtuple
from math import radians,degrees,exp,pi

from rigid import Pose,mm,tr,mv,mul,rpy,angles,add,sub,ZERO,I,transform
from statics import require,number,vector,support
from attitude11 import (Raw,ASCALE,GSCALE,calibrate,Observer,dR,norm,
                        orthogonal,rotation)
from balance11 import control,targets,preview
from direction import Constant
from spatial import PosturePath
from gait import schedule,foot,phase_info
from trajectory import retime
from leg_frames import LEGS,home_targets
from spider_math_hip import body_fk,MOUNTS

Row=namedtuple('Row','t fix cmd truth desired joints support margin next_ik')
Trial=namedtuple('Trial','cal rows raw')
DEG=pi/180.


def replay(raw,mount=I,heading=0.,cal_time=2.,desired=(0.,0.),kf=2.,kt=2.,
           cap=radians(10),max_dt=.1,offset=ZERO,gain=(1.,1.,1.)):
    """For a physical IMU log, compute attitude and a suggested tilt rate only."""
    raw=list(raw)
    cal=calibrate(raw,cal_time,max_dt,offset,gain)
    require(cal.first_index<len(raw),'Need data after stationary calibration')
    obs=Observer(cal,mount,heading,kf,max_dt=max_dt,offset=offset,gain=gain)
    Rd=rpy(*vector(desired,'posture',2),heading)
    def record(fix):
        cmd=control(fix.R,Rd,kt=kt,cap=cap)
        return Row(fix.t-cal.start,fix,cmd,None,Rd,None,(),None,None)
    rows=[record(obs.fix)]
    rows.extend(record(obs.step(s)) for s in raw[cal.first_index:])
    return Trial(cal,rows,raw)


def virtual_sample(t,R,omega,mount=I,acc_W=ZERO,drift=ZERO,ar=2,gr=250):
    """Simulated IMU at body origin with sensor-axis bias and quantization.
    acc_W is translation in mm/s^2. drift is a residual sensor rate in rad/s.
    """
    f=mv(tr(R),add((0.,0.,1.),mul(1./9806.65,acc_W)))
    g=add(mv(tr(mount),omega),drift)
    a=tuple(round(ASCALE[ar]*x) for x in mv(tr(mount),f))
    w=tuple(round(GSCALE[gr]*degrees(x))+b for x,b in zip(g,(41,-63,92)))
    return Raw(t,a,w,ar,gr)


def simulate(case='level',start=None,desired=(0.,0.),mount=I,heading=0.,
             kf=2.,kt=2.,cap=radians(10),hz=100.,duration=None,
             lag=.08,drift=radians(.1),cal_time=2.,max_dt=.1,
             limits=None,min_sigma=0.,speeds=None,accels=None,ground_offsets=None):
    """Toy angular-rate tracker for filter and sign checks, not servo dynamics.
    Walk reuses Step 10 world foot trajectories. Their position is enforced
    kinematically. Truth is never passed to the posture controller.
    """
    require(case in ('level','walk','drift','pulse'),'Unknown demo')
    walk=case=='walk'
    quiet=case in ('pulse','drift')
    if duration is None:
        duration=18. if walk else 60. if case=='drift' else 5.
    if start is None:
        start=(0.,0.) if quiet or walk else (5*DEG,-3*DEG)
    start=vector(start,'initial roll and pitch',2)
    desired=vector(desired,'target roll and pitch',2)
    require(max(map(abs,start+desired))<pi/2,'Use upright roll and pitch')
    require(number(lag,'lag')>=0.,'Rate lag must be nonnegative')
    require(0.<number(hz,'frequency')<=2000 and 0.<number(duration,'duration')<=3600,
            'Need 0 < Hz <= 2000 and 0 < duration <= 3600 s')
    require(number(cal_time,'stationary interval')>0.,'Need a positive calibration time')
    require(number(hz,'rate')*duration<=300000 and cal_time*hz<=60000,
            'Shorten the sample series for this offline example')
    require(not walk or duration==18.,'The Step 10 walk has a fixed 18 s window')
    require(not quiet or (not any(start+desired)),'Stationary estimator demos start and stay level')
    number(drift,'gyro drift')
    mount=rotation(mount)
    R=rpy(*start,number(heading,'heading'))
    ncal=round(cal_time*hz)
    require(ncal>=9,'Use at least 10 startup samples')
    raw=[virtual_sample(j*cal_time/ncal,R,ZERO,mount) for j in range(ncal+1)]
    cal=calibrate(raw,cal_time,max_dt)
    obs=Observer(cal,mount,heading,kf,max_dt=max_dt)
    n=max(1,round(duration*hz))
    dt=duration/n
    require(dt<=max_dt+1.e-10,'Increase the sample rate or the maximum timestamp gap')
    track=1.-exp(-dt/lag) if lag else 1.
    period=6.
    base=Constant((5.,0.,DEG) if walk else ZERO,period,'body',heading,3 if walk else None)
    path=PosturePath(base,desired+(0.,) if walk else ZERO,False)
    timing=schedule('ripple')
    home=home_targets()
    if ground_offsets is not None:
        require(case=='level','Known ground offsets require the six-foot planted level demo')
        dz=vector(ground_offsets,'ground offsets',6)
        home={l:add(home[l],(0.,0.,delta)) for l,delta in zip(LEGS,dz)}
    from leg_guard15 import Guard
    guard=Guard() if not quiet else None
    rows=[]
    omega=ZERO
    for j in range(n+1):
        t=j*dt
        r=t/period
        ref=path.at(r).retime(period)
        Rd=ref.R if walk else rpy(*desired,heading)
        if j:
            spike=(0.,0.,0.)
            if case=='pulse' and 1.<=t<1.25:
                spike=(.70*9806.65,0.,0.)
            residual=(0.,0.,drift) if case=='drift' else ZERO
            raw.append(virtual_sample(cal_time+t,R,omega,mount,add(ref.a,spike),residual))
            obs.step(raw[-1])
        fix=obs.fix
        cmd=control(fix.R,Rd,ref.w,ref.v,kt,cap)
        z,stance,margin,next_ik=None,(),None,None
        if not quiet:
            # x,y,z use the known Step 10 reference. They do not come from the IMU.
            T=Pose(fix.R,ref.p)
            feet={l:retime(foot(r,l,home[l],timing,ZERO,20.,path.total,path),period)
                  for l in LEGS}
            swing=phase_info(r,timing,path.total,not walk)[0]
            stance=tuple(l for l in LEGS if l not in swing)
            try:
                z=targets(T,cmd.twist,feet,limits,min_sigma)
                guard.check(rows[-1].joints.angles if rows else z.angles,z.angles,limits)
                if j<n:
                    rn=(j+1)*dt/period
                    ft={l:retime(foot(rn,l,home[l],timing,ZERO,20.,path.total,path),period)
                        for l in LEGS}
                    _,nxt=preview(T,cmd.twist,dt,ft,limits,min_sigma)
                    next_ik=nxt.angles
                    guard.check(z.angles,next_ik,limits)
                # Signed margin of centered COM against scheduled world contacts.
                margin=support({l:feet[l].p for l in stance},ref.p)[1]
                require(margin>0.,'COM outside or on support boundary')
                for l in LEGS:
                    recon=transform(T,body_fk(MOUNTS[l],z.angles[l]))
                    require(norm(sub(recon,feet[l].p))<1.e-6,l+' world reconstruction')
                    if speeds:
                        for k,s in enumerate(speeds):
                            if s is not None:
                                require(abs(z.rates[l][k])<=s+1.e-10,l+' joint speed cap')
                                if next_ik is not None:
                                    require(abs(next_ik[l][k]-z.angles[l][k])<=dt*s+1.e-10,
                                            l+' IK preview exceeds speed cap')
                    if rows:
                        before=rows[-1].joints
                        if speeds:
                            for k,s in enumerate(speeds):
                                if s is not None:
                                    require(abs(z.angles[l][k]-before.angles[l][k])<=dt*s+1.e-10,
                                            l+' position step exceeds joint speed cap')
                        if accels:
                            for k,a in enumerate(accels):
                                if a is not None:
                                    require(abs(z.rates[l][k]-before.rates[l][k])<=dt*a+1.e-10,
                                            l+' sampled rate change exceeds acceleration cap')
            except ValueError as e:
                raise ValueError('At t={:.5f} s, {}'.format(t,e))
        rows.append(Row(t,fix,cmd,R,Rd,z,stance,margin,next_ik))
        if not quiet:
            # Prescribed angular-rate response with finite lag. The disturbance
            # is applied to the plant, not to the orientation estimate.
            extra=(10*DEG,-6*DEG,0.) if walk and 6.<=t<6.4 else ZERO
            omega=add(omega,mul(track,sub(add(cmd.omega,extra),omega)))
            R=orthogonal(mm(R,dR(omega,dt)))
    return Trial(cal,rows,raw)


def write_output(trial,path):
    header=['time_since_cal_s','acc_norm_g','acc_weight','tilt_error_deg']
    for tag in ('est','target','sim_truth'):
        header.extend(tag+'_'+x+'_deg' for x in ('roll','pitch','yaw'))
    for tag in ('gyro','tilt_correction','omega_request'):
        header.extend(tag+'_'+x+'_deg_s' for x in 'xyz')
    header+=['support_legs','static_margin_mm','min_sigma_mm_rad']
    has_joints=trial.rows[0].joints is not None
    if has_joints:
        for leg in LEGS:
            header.extend(leg+'_'+j+'_deg' for j in 'hka')
            header.extend(leg+'_d'+j+'_deg_s' for j in 'hka')
            header.extend(leg+'_next_'+j+'_deg' for j in 'hka')
    with open(path,'x',encoding='utf-8',newline='') as fp:
        w=csv.writer(fp)
        w.writerow(header)
        for r in trial.rows:
            f,c=r.fix,r.cmd
            row=[r.t,norm(f.accel),f.trust,degrees(c.angle)]
            for mat in (f.R,r.desired,r.truth):
                row.extend(map(degrees,angles(mat)) if mat is not None else (None,)*3)
            for v in (f.omega,c.correction,c.omega):
                row.extend(map(degrees,v))
            row.extend((' '.join(r.support),r.margin,r.joints.min_sigma if has_joints else None))
            if has_joints:
                for leg in LEGS:
                    row.extend(map(degrees,r.joints.angles[leg]+r.joints.rates[leg]))
                    row.extend(map(degrees,r.next_ik[leg]) if r.next_ik else (None,)*3)
            w.writerow(row)
