"""Run with python3 workspace.py --test. All example limits here are synthetic."""
from math import cos, hypot, pi, radians, sin, sqrt
import os
import random
from tempfile import TemporaryDirectory

from workspace import (G, MOUNTS, LEGS, assess, check_all, fore_aft, geometry,
                       estimates, lower_body, outward, shared_limits,
                       raised_body, read_limits, template)
from leg_frames import home_targets, shifted_targets
from spider_math_hip import self_test, body_fk


def run():
    self_test()
    count = [0]

    def check(ok, description):
        if not ok:
            raise AssertionError(description)
        count[0] += 1

    def rejected(fn, description):
        try:
            fn()
        except (ValueError, FileExistsError):
            check(True, description)
            return
        raise AssertionError(description)

    x0, H0, low, high, xmax, Hmax = geometry()
    check(abs(low-51.97) < 1.e-8 and abs(high-195.95)<1.e-8, 'drawing dimensions')
    check(abs(hypot(xmax-G.L0, H0-G.dz)-high)<1.e-8,'fixed-height wall')
    check(abs(hypot(x0-G.L0, Hmax-G.dz)-high)<1.e-8,'vertical wall')
    check(abs(raised_body({}).value-Hmax+H0)<1.e-8, 'height path')
    for leg, point in home_targets().items():
        home = assess(leg, point, {})
        check(max(map(abs,home.q))<1.e-10 and len(home.missing)==3, 'unknown is distinct from passed')
        check(abs(home.D-hypot(G.L1,G.L2))<1.e-8, 'home D')
        pair = (leg, 'k')
        check(assess(leg,point,{pair:(.1,.2)}).problems, 'zero outside a joint bound')
    for sign in (-1,1):
        boundary = fore_aft({},sign)
        check(boundary.leg==('LF' if sign==1 else 'RR'),'first geometric wall')
        for step,expected in [(-1.e-3, True), (1.e-3,False)]:
            positions = shifted_targets((boundary.value+sign*step,0.,0.))
            good = all(not a.problems for a in check_all(positions,{}).values())
            check(good==expected,'both sides of first geometric wall')
        for dy in (0.,-G.dy):
            g = G._replace(dy=dy)
            altered = fore_aft({},sign,g)
            check(sign*altered.value>0 and (dy==0 or altered.leg!=boundary.leg),'dy sign')
    m = MOUNTS['LF']
    rejected(lambda:assess('LF',tuple(m[:3]),{}),'inside yaw offset')
    straight = body_fk(m,(0.,0.,pi/2))
    folded = body_fk(m,(0.,pi,-pi/2))
    for target in [straight,folded]:
        check(any('singular' in s for s in assess('LF',target,{}).problems),'singular wall')
    rejected(lambda:assess('LF',(float('nan'),0.,0.),{}),'reject nonfinite')
    rejected(lambda:check_all({},{}),'require six feet')

    # This artificial interval checks an exit and re-entry at a knee reversal.
    # Both endpoints pass but the interior contains a disallowed configuration.
    limits = {('LR','k'):(radians(-3.56),radians(50.))}
    edge = fore_aft(limits,1)
    check(edge.leg=='LR' and 70<edge.value<83 and 'k below' in edge.reason,'nonmonotone knee')
    for s, allowed in [(0,True),(edge.value-.001,True),(edge.value+.001,False),
                       (83,False),(94,True)]:
        pt=shifted_targets((s,0,0))['LR']
        check((not assess('LR',pt,limits).problems)==allowed,'angle re-entry')
    ankle = radians(20.)
    rise = raised_body({('RM','a'):(radians(-50.),ankle)})
    exact = sqrt(G.L2**2+2*G.L1*G.L2*sin(ankle))-G.L2
    check(rise.leg=='RM' and abs(rise.value-exact)<1.e-7,'analytic ankle guard')
    limited=fore_aft({('RM','h'):(radians(-40.),radians(5.))})
    check(limited.leg=='RM' and abs(limited.value-(x0*sin(radians(5.))+G.dy)/cos(radians(5.))+G.dy)<1.e-7,'hip limit')
    with TemporaryDirectory() as d:
        path=os.path.join(d,'bounds.csv')
        template(path)
        check(not read_limits(path),'blank template')
        rejected(lambda:template(path),'never overwrite')
        with open(path) as f:
            header=f.readline()
        def write(row):
            with open(path,'w') as f:
                f.write(header+row+'\n')
        write('LF,h,-42,32,2')
        check(read_limits(path)=={('LF','h'):(radians(-40),radians(30))},'margin')
        for wrong in ['RR,k,0,0,','LF,h,-1,1,2','RM,h,0,,','RM,a,-1,2,-3','RM,a,nan,0,',
                      'LG,a,-1,2,','LF,k,,,\nLF,k,,,','LF,k,0,Inf,1']:
            write(wrong)
            rejected(lambda:read_limits(path),'invalid interval')
    example = estimates()
    h30 = radians(30.)
    middle_reach = (x0*sin(h30)+G.dy)/cos(h30)-G.dy
    check(len(example)==18 and all(example[l,'h']==(-radians(d),radians(d))
          for l,d in [('LF',40),('RF',40),('LR',40),('RR',40),('LM',30),('RM',30)]),'six hip caps')
    check(raised_body(example).leg=='all' and lower_body(example).leg=='all','shared stops')
    check(abs(fore_aft(example).value-middle_reach)<1.e-6,'estimate forward limit')
    check(abs(fore_aft(example,-1).value+middle_reach)<1.e-6,'estimate reverse limit')
    # Check vertical and outward results against independent closed-form boundaries.
    km,am = example['LM','k'][0],example['LM','a'][0]
    at_min = G.dz+sqrt(G.L2**2+2*G.L1*G.L2*sin(am))
    at_max = G.dz-G.L1*sin(km)+sqrt(G.L2**2-G.L1**2*(1-cos(km))**2)
    at_outer = G.L0+G.L1*cos(km)+sqrt(G.L2**2-(G.L2+G.L1*sin(km))**2)
    check(abs(H0-lower_body(example).value-at_min)<1.e-7,'ankle caps lowering')
    check(abs(H0+raised_body(example).value-at_max)<1.e-7,'knee caps rise')
    check(abs(x0+outward(example).value-at_outer)<1.e-7,'knee caps reach')
    check(len(shared_limits(-1.,1.,-.1,.1,-1.,1.))==18,'common bounds')
    rejected(lambda:shared_limits(-.1,None),'incomplete pair')
    with TemporaryDirectory() as d:
        path=os.path.join(d,'shared.csv')
        template(path,prefill=True)
        check(read_limits(path)==example,'provisional template')
        with open(path,'a') as fp:
            fp.write('RM,k,-20,55,2\nLR,k,,,\n')
        supplied=read_limits(path)
        check(supplied['RM','k']==(radians(-18),radians(53)), 'per-leg exception')
        check(('LR','k') not in supplied,'blank override')
    # Independent coordinate composition and loopback tests.
    rng=random.Random(4629)
    for dy in (G.dy,0.,-G.dy):
        g=G._replace(dy=dy)
        for leg in LEGS:
            m=MOUNTS[leg]
            for _ in range(150):
                q=h,k,a=(rng.uniform(-1.1,1.1),rng.uniform(-.28,.61),rng.uniform(-.39,.91))
                A=m.alpha+h
                x=g.L0+g.L1*cos(k)+g.L2*cos(k+a-pi/2)
                z=-g.dz+g.L1*sin(k)+g.L2*sin(k+a-pi/2)
                target=(m.bx+x*cos(A)-dy*sin(A), m.by+x*sin(A)+dy*cos(A), m.bz+z)
                res=assess(leg,target,{},g)
                check(not res.problems and max(abs(u-v) for u,v in zip(res.q,q)) < 1.e-8,
                      'random home branch')
    print('Passed {} additional workspace checks.'.format(count[0]))


if __name__=='__main__':
    run()
