"""Verification for the position Jacobian. No device or third-party dependencies."""
import random
from math import sin, cos, asin, pi, radians, isfinite, sqrt
from spider_math_hip import (G, MOUNTS, ZERO, fk3, body_fk, dot, jacobian,
                             joint_rates, load_torque, matvec, rz, add, sub)
from step7 import (LEGS, relative_rates, stance_rates, analyze, speed_factor,
                   jacobian_in_body, warnings, singular_values)
from workspace import estimates
from workspace_tests import run as test_step6


def run_tests():
    test_step6()
    counter = [0]
    worst = [0.]
    def check(ok, label):
        if not ok:
            raise AssertionError(label)
        counter[0]+=1
    def close(v, w, tol=1.e-8):
        check(len(v)==len(w) and all(abs(a-b)<=tol for a,b in zip(v,w)), (v,w))
    def reject(fn, *args):
        try:
            fn(*args)
        except ValueError:
            check(True, 'rejected')
        else:
            raise AssertionError('expected failure')
    def det(M):
        (a,b,c),(d,e,f),(g,h,i)=M
        return a*(e*i-f*h)-b*(d*i-g*f)+c*(d*h-g*e)

    x0=G.L0+G.L1
    close(jacobian(ZERO)[0],(-G.dy,G.L2,G.L2))
    close(jacobian(ZERO)[1],(x0,0.,0.))
    close(jacobian(ZERO)[2],(0.,G.L1,0.))
    close(joint_rates(ZERO,(0.,0.,20.)),(0.,20./G.L1,-20./G.L1))
    close(load_torque(ZERO,(0.,0.,1.)),(0.,G.L1/1000.,0.))
    close(singular_values(((1.,0.,0.),(0.,2.,0.),(0.,0.,3.))),(3.,2.,1.))
    close(singular_values(((1.,1.,0.),(1.,1.,0.),(0.,0.,0.))),(2.,0.,0.))

    k=radians(-33.)
    a=asin(-(G.L0+G.L1*cos(k))/G.L2)-k
    check(not warnings('LF',(0.,k,a),estimates())[1], 'inside known position intervals')
    for q in [(0.,0.,pi/2),(-1.2,.3,-pi/2),(.4,k,a),(0.,k,a)]:
        data=analyze(q)
        check(data['inverse_blocks'] and data['sv'][-1]<1.e-9,'singularity')
        reject(joint_rates,q,(1.,2.,3.))
    check(analyze((0.,0.,radians(89.)))['condition'] > 300.,'bad conditioning')
    check(analyze((0.,0.,radians(100.)))['det']<0.,'other ankle bend')
    check(not analyze((0.,0.,radians(100.)))['inverse_blocks'],'other bend is locally regular')
    check(speed_factor((0.,-2.,4.),(1.,1.,1.))==.25,'common factor')
    check(speed_factor(ZERO,(1.,1.,1.))==1.,'zero speed')
    reject(speed_factor,ZERO,(0.,0.,0.))
    reject(analyze,(0.,float('nan'),0.))
    check(warnings('RM',(0.,0.,radians(-30.)),estimates(),(0.,0.,-.1))[1],
          'outward motion at the ankle bound')
    rng=random.Random(701)
    for g in [G,G._replace(dy=0.),G._replace(dy=-G.dy)]:
        for n in range(250):
            leg=LEGS[n%6]
            q=(rng.uniform(-1.3,1.3),rng.uniform(-.6,1.1),rng.uniform(-.5,1.73))
            data=analyze(q,g)
            A=data['J']
            B=jacobian_in_body(leg,q,g)
            vals=data['sv']
            check(abs(det(A)-data['det'])<2.e-8,'determinant')
            check(abs(vals[0]*vals[1]*vals[2]-abs(det(A)))<1.e-7,'product of singular values')
            close(vals,singular_values(B))
            for j in range(3):
                eps=1.e-6
                change=tuple(eps if j==i else 0. for i in range(3))
                hi=body_fk(MOUNTS[leg],add(q,change),g)
                lo=body_fk(MOUNTS[leg],sub(q,change),g)
                diff=[(u-v)/(2*eps) for u,v in zip(hi,lo)]
                expected=[row[j] for row in B]
                worst[0]=max(worst[0],max(abs(a-b) for a,b in zip(diff,expected)))
                close(diff,expected,2.e-7)
            qd=tuple(rng.uniform(-.7,.7) for j in range(3))
            v=matvec(A,qd)
            if not data['inverse_blocks']:
                close(joint_rates(q,v,g),qd)
                close(relative_rates(leg,q,matvec(B,qd),g),qd)
            F=tuple(rng.uniform(-10.,10.) for j in range(3))
            tau=load_torque(q,F,g)
            check(abs(dot(F,v)/1000.-dot(tau,qd))<1.e-10,'power identity')

    # Compare world positions on both sides of time zero using a body that
    # simultaneously translates and turns. Planted feet have zero derivative.
    poses={name:(.05*i,.08-.04*i,-.13+.07*i) for i,name in enumerate(LEGS)}
    u=(12.,-4.,.19)
    rates=stance_rates(poses,u)
    for leg in LEGS:
        def world(t):
            q=add(poses[leg],tuple(t*r for r in rates[leg]))
            return add((u[0]*t,u[1]*t,0.),rz(u[2]*t,body_fk(MOUNTS[leg],q)))
        eps=1.e-5
        close([v/(2*eps) for v in sub(world(eps),world(-eps))],ZERO,1.e-7)
    print('Passed {} Step 7 checks. Largest body Jacobian difference = {:.3g} mm/rad.'.format(
        counter[0],worst[0]))


if __name__=='__main__':
    run_tests()
