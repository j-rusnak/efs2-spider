"""Static identities and failure cases. Synthetic inputs, no robot hardware."""
from random import Random
from math import sin, cos
from leg_frames import home_targets
from spider_math_hip import (G,MOUNTS,ZERO,sub,add,body_fk,dot,
                             tripod_loads,support_margin)
from statics import (LEGS,TRIPOD_A,TRIPOD_B,GRAVITY,link_centers,gravity,
                     external,load_shares,torque_interval,support)
from stance import template,parse,evaluate,reference,assembly


def sample():
    # Numbers for software verification only.
    d=template()
    for key,mass,point in [('body',1.5,ZERO),('hip',.1,[22,8,-10]),
                           ('upper',.15,[30,12,2]),('lower',.1,[5,-6,-45])]:
        d[key]={'kg':mass,'center_mm':point}
    return d


def run():
    count=[0]
    def check(condition):
        if not condition:
            raise AssertionError('Failed check '+str(count[0]+1))
        count[0]+=1
    def near(a,b,tol=1e-8):
        check(abs(a-b)<tol)
    def rejected(fn):
        try:
            fn()
        except ValueError:
            check(True)
            return
        raise AssertionError('Expected a ValueError')
    rng=Random(756)
    p=home_targets()
    for legs in [TRIPOD_A,TRIPOD_B,LEGS]:
        pts={l:p[l] for l in legs}
        result=evaluate(reference(),legs)
        check(result['hold_Nm'] is None and result['weight_N'] is None)
        near(result['margin_mm'],91.65373556477 if len(legs)==3 else 174.87769820186)
        if len(legs)==3:
            near(result['shares'][legs[1]],.4206815160681353)
        for i in range(50):
            b=[rng.random() for l in legs]
            com=tuple(sum(w*p[l][j] for w,l in zip(b,legs))/sum(b) for j in range(2))
            sol=load_shares(pts,com)
            near(sum(sol.values()),1.)
            for j in range(2):
                near(sum(sol[l]*p[l][j] for l in legs),com[j])
            near(support(pts,com)[1],support_margin(pts.values(),com))
            if len(legs)==3:
                for leg,w in zip(legs,tripod_loads(list(pts.values()),com,1.)):
                    near(sol[leg],w)
    outside=evaluate(reference((200,0)),TRIPOD_A)
    check(outside['issues'] and outside['shares'] is None)
    edge=evaluate(reference(p['RF'][:2]),TRIPOD_A)
    near(edge['margin_mm'],0.)
    near(edge['shares']['RF'],1.)
    check(bool(edge['issues']))
    rejected(lambda:load_shares({'a':(0,0),'b':(0,1),'c':(0,2)},ZERO))
    rejected(lambda:evaluate(reference(),['LF','RF','LF']))
    rejected(lambda:parse(template()))
    rejected(lambda:reference((0,float('nan'))))
    rejected(lambda:reference(mass=-1))
    synthetic=sample()
    synthetic['friction_mu']=-.1
    rejected(lambda:parse(synthetic))
    check(assembly([dict(kg=1,center_mm=[4,0,0]),dict(kg=3,center_mm=[0,0,8])],'body')==
          (4.,(1.,0.,6.)))
    model=parse(sample())
    r=evaluate(model,TRIPOD_A)
    near(model['total_kg'],3.6)
    near(r['com_B_mm'][0],0.)
    near(r['com_B_mm'][1],0.)
    check(not r['issues'])
    check(r['hold_Nm']['LF']==r['gravity_Nm']['LF'])
    near(r['external_Nm']['LM'][1],r['forces_B_N']['LM'][2]*G.L1/1000.)
    near(r['gravity_Nm']['RF'][2],GRAVITY*.1*5/1000)
    near(r['gravity_Nm']['RF'][1],GRAVITY*(.15*30+.1*(G.L1+5))/1000)
    model['caps']=[None,.8,None]
    check(bool(evaluate(model,TRIPOD_A)['issues']))
    check(not evaluate(model,LEGS)['issues'])
    model['caps']=[None]*3
    model['target']=100.
    check(bool(evaluate(model,TRIPOD_B)['issues']))
    model['target']=None
    # A lifted foot still contributes to the total center of mass.
    data=sample()
    data['angles_deg']['LF']=[6.,12.,-8.]
    raised=parse(data)
    check(raised['com']!=model['com'])
    check(not evaluate(raised,TRIPOD_A)['issues'])
    rejected(lambda:evaluate(raised,LEGS))
    data['angles_deg']['LF']=[0.,-8.,0.]
    rejected(lambda:evaluate(parse(data),TRIPOD_A))
    # Closed tangential force pair along the line joining two contacts.
    f=dict(r['forces_B_N'])
    for leg,sgn in [('RF',1.),('RR',-1.)]:
        f[leg]=add(f[leg],tuple(.004*sgn*x for x in sub(p['RF'],p['RR'])))
    model['mu']=.5
    check(not evaluate(model,TRIPOD_A,measured=f)['issues'])
    model['mu']=.01
    check(bool(evaluate(model,TRIPOD_A,measured=f)['issues']))
    model['mu']=None
    check(any('friction' in x for x in evaluate(model,TRIPOD_A,measured=f)['unknown']))
    f['LM']=add(f['LM'],(0.,1.,0.))
    check(bool(evaluate(model,TRIPOD_A,measured=f)['issues']))
    del f['LM']
    rejected(lambda:evaluate(model,TRIPOD_A,measured=f))
    # Feasible redistribution across a redundant stance with a capped contact.
    bounds={l:(0.,1.) for l in LEGS}
    bounds['RF']=(0.,.07)
    s=load_shares(p,ZERO,bounds)
    near(s['RF'],.07)
    near(sum(s.values()),1.)
    check(load_shares(p,ZERO,{l:(0.,.1) for l in LEGS}) is None)
    lo,hi=torque_interval((0.,-.3,0.),(0.,-.01,0.),(None,.1,None),100.)
    near(lo,.2)
    near(hi,.4)
    # Central differences at randomized leg poses with off-axis centers.
    max_error=0.
    for i in range(300):
        q=tuple(rng.uniform(-1.3,1.3) for _ in range(3))
        mass=tuple(rng.uniform(.01,.42) for _ in range(3))
        offsets=tuple(tuple(rng.uniform(-90,90) for _ in range(3)) for _ in range(3))
        mount=MOUNTS[LEGS[i%6]]
        F=tuple(rng.uniform(-10,10) for _ in range(3))
        def U(pos):
            return .001*GRAVITY*sum(m*r[2] for m,r in zip(mass,link_centers(pos,offsets)))
        grad=gravity(q,mass,offsets)
        ext=external(q,mount,F)
        for j in range(3):
            step=1e-6
            diff=tuple(step if t==j else 0. for t in range(3))
            hi,lo=add(q,diff),sub(q,diff)
            error=abs((U(hi)-U(lo))/(2*step)-grad[j])
            max_error=max(max_error,error)
            check(error<1e-8)
            motion=sub(body_fk(mount,hi),body_fk(mount,lo))
            near(.001*dot(F,motion)/(2*step),ext[j])
        cc=link_centers(q,(ZERO,(G.L1,0.,0.),(0.,G.dy,-G.L2)))
        near(cc[1][0],G.L0+G.L1*cos(q[1]))
        near(cc[2][0],cc[1][0]+G.L2*sin(q[1]+q[2]))
        near(cc[2][2],cc[1][2]-G.L2*cos(q[1]+q[2]))
    print('Passed {} static checks. Largest gravity gradient discrepancy = {:.3g} N m.'.format(
          count[0],max_error))


if __name__=='__main__':
    run()
