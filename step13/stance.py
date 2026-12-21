"""Spider Robot 7.5 and 7.6. Static support on level ground, offline only."""
import argparse
from rigid import I, mv, tr
import csv
import json
from math import radians, degrees, isfinite
from statics import (LEGS, G, GRAVITY, MOUNTS, TRIPOD_A, TRIPOD_B, ZERO,
                     number, vector, require, support, load_shares, mass_properties,
                     body_fk, sub, external, torque_interval, force_checks)
from spider_math_hip import Geometry, Mount, check_geometry, center_of_mass
from workspace import hip_caps
from workspace import read_limits, estimates, joint_report, JOINTS
from step7 import analyze

SETS = {'all': LEGS, 'A': TRIPOD_A, 'B': TRIPOD_B}


def template():
    def blank():
        return dict(kg=None, center_mm=[None]*3)
    return dict(body=blank(), hip=blank(), upper=blank(), lower=blank(),
                geometry_mm=dict(G._asdict()),
                mounts_mm_deg={l:list(m[:3])+[degrees(m.alpha)] for l,m in MOUNTS.items()},
                angles_deg={l:list(ZERO) for l in LEGS}, gravity_m_s2=GRAVITY,
                usable_torque_Nm=[None,None,None], friction_mu=None,
                min_margin_mm=None)


def keys(x, fields, name):
    require(isinstance(x,dict) and set(x)==set(fields),
            name+' needs these keys: '+', '.join(map(str,fields)))


def assembly(row, name):
    """Accept one measured solid or a list of parts in one common local datum."""
    rows = row if isinstance(row,list) else [row]
    require(rows, 'Empty assembly '+name)
    parts = []
    for part in rows:
        keys(part,('kg','center_mm'),name)
        mass=number(part['kg'],name+' kg')
        require(mass>=0,name+' has negative mass')
        parts.append((mass,vector(part['center_mm'],name+' center_mm')))
    total=sum(m for m,c in parts)
    require(total>0 or name!='body','Body needs positive mass')
    return total, center_of_mass(parts) if total else ZERO


def parse(d):
    """Parse a complete measurement file. Never silently substitute missing masses."""
    keys(d,template(),'model')
    parts=[assembly(d[name],name) for name in ('body','hip','upper','lower')]
    keys(d['geometry_mm'],G._fields,'geometry_mm')
    geom=Geometry(*(number(d['geometry_mm'][f],f) for f in G._fields))
    check_geometry(geom)
    require(geom.L0>=0 and geom.dz>=0,'L0 and dz are unsigned dimensions')
    keys(d['mounts_mm_deg'],LEGS,'mounts_mm_deg')
    keys(d['angles_deg'],LEGS,'angles_deg')
    mounts,poses={},{}
    for leg in LEGS:
        x,y,z,alpha=vector(d['mounts_mm_deg'][leg],leg+' mount',4)
        mounts[leg]=Mount(x,y,z,radians(alpha))
        poses[leg]=tuple(map(radians,vector(d['angles_deg'][leg],leg+' angles')))
    g=number(d['gravity_m_s2'],'gravity')
    require(g>0,'Gravity magnitude must be positive')
    caps=d['usable_torque_Nm']
    require(isinstance(caps,list) and len(caps)==3,'Three usable torques or nulls required')
    for cap in caps:
        require(cap is None or number(cap,'torque')>0,'Usable torque must be positive')
    for name in ('friction_mu','min_margin_mm'):
        require(d[name] is None or number(d[name],name)>=0,name+' must be nonnegative')
    ms,cs=zip(*parts[1:])
    m,c,centers,grav=mass_properties(poses,parts[0][0],parts[0][1],ms,cs,geom,mounts,g)
    energy={l:0.001*g*sum(mass*p[2] for mass,p in zip(ms,centers[l])) for l in LEGS}
    return dict(poses=poses, geom=geom, mounts=mounts, total_kg=m, com=c,
                centers=centers, gravity=grav, weight=m*g, caps=caps, masses=ms, g=g,
                energy_J=energy, mu=d['friction_mu'], target=d['min_margin_mm'], mode='component model')


def reference(xy=(0.,0.),mass=None):
    x,y=vector(xy,'projected center',2)
    require(mass is None or number(mass,'total kg')>0,'Mass in kg must be positive')
    return dict(poses={leg:ZERO for leg in LEGS},geom=G,mounts=MOUNTS,com=(x,y,0.),
                weight=None if mass is None else mass*GRAVITY,total_kg=mass,
                gravity=None, caps=[None]*3, mu=None,target=None,mode='home geometry only')


def evaluate(state, stance, limits=None, measured=None):
    """Return a report for a static snapshot. Input forces are optional in B.

    In reference mode absolute loads require total mass, and net actuator torques
    remain unknown. In a full model, all six legs are included at their own pose.
    """
    stance=tuple(stance)
    require(len(set(stance))==len(stance) and 3<=len(stance)<=6 and set(stance)<=set(LEGS),
            'Use 3 to 6 distinct leg labels')
    poses,geom,mounts=state['poses'],state['geom'],state['mounts']
    c,W,grav,caps=state['com'],state['weight'],state['gravity'],state['caps']
    # Support, gravity and normal reactions use axes parallel to W and a
    # common origin at B, even when the chassis is tilted.
    R=state.get('R_WB',I)
    Q=tr(R)
    bodyfeet={l:body_fk(mounts[l],poses[l],geom) for l in LEGS}
    allfeet={l:mv(R,x) for l,x in bodyfeet.items()}
    c=mv(R,c)
    feet={l:allfeet[l] for l in stance}
    level=next(iter(feet.values()))[2]
    require(all(abs(p[2]-level)<=1e-6 for p in feet.values()),
            'Supporting feet must share one ground height in the horizontal ground frame')
    require(all(p[2]>=level-1e-6 for p in allfeet.values()),
            'A non-supporting foot is below the contact plane')
    hull,margin,edge=support(feet,c)
    issues,unknown,notes=[],[],[]
    missing=set()
    for l in LEGS:
        absent,bad,_=joint_report(l,poses[l],limits or {})
        missing.update(absent)
        issues.extend(l+' '+msg for msg in bad)
        a=analyze(poses[l],geom)
        if a['inverse_blocks']:
            notes.append(l+' singular for foot motion')
        elif a['x']<=0 or abs(poses[l][2])>=radians(90):
            notes.append(l+' outside the home IK branch')
    if missing:
        unknown.append('travel limits for '+', '.join(j for j in JOINTS if j in missing))
    if margin < -1e-7:
        issues.append('COM projection outside support polygon')
    elif margin <= 1e-7:
        issues.append('On the support boundary, no positive tipping margin')
    if state['target'] is not None and margin < state['target']-1e-7:
        issues.append('Below configured minimum margin')
    unloaded=[l for l in LEGS if l not in stance and abs(allfeet[l][2]-level)<=1e-6]
    if unloaded:
        notes.append('Unloaded feet at floor height: '+', '.join(unloaded))
    unit={l:external(poses[l],mounts[l],R[2],geom) for l in LEGS}
    r=dict(mode=state['mode'],support=stance,feet_B_mm=bodyfeet,projected_com_mm=c[:2],
           total_kg=state['total_kg'],weight_N=W,hull=hull,margin_mm=margin,limiting_edge=edge,
           issues=issues,unknown=unknown,notes=notes,gravity_Nm=grav,
           forces_B_N=None,shares=None,external_Nm=None,hold_Nm=None,force_checks=None,
           contact_Nm_per_N_total=None,torque_reserve_Nm=None)
    if grav is not None:
        r.update(com_B_mm=state['com'],centers_B_mm=state['centers'],leg_energy_J=state['energy_J'])
    else:
        unknown.append('leg gravity and net holding torques need a mass model')
    if any(cap is None for cap in caps):
        unknown.append('usable torque for '+', '.join(j for j,b in zip(JOINTS,caps) if b is None))
    if measured is None:
        shares=load_shares(feet,c)
        r['method']='vertical reactions' if len(stance)==3 else 'vertical reactions closest to equal sharing'
        if shares is None:
            issues.append('No nonnegative vertical load distribution')
            return r
        if grav is not None and any(x is not None for x in caps):
            bounds={l:torque_interval(grav[l],unit[l],caps,W) for l in stance}
            best=load_shares(feet,c,bounds)
            if best is None:
                issues.append('No vertical split fits specified stance torque limits. Showing unconstrained split')
            else:
                shares=best
                r['method']+=' with entered torque bounds'
        r['shares']=shares
        r['contact_Nm_per_N_total']={l:tuple(b*shares.get(l,0.) for b in unit[l]) for l in LEGS}
        if W is None:
            unknown.append('absolute forces need total mass')
            return r
        forces={l:(0.,0.,s*W) for l,s in shares.items()}
    else:
        require(grav is not None,'Given force vectors require a component model')
        keys(measured,stance,'forces in B')
        forces={l:mv(R,vector(measured[l],l+' force')) for l in stance}
        r['shares']={l:f[2]/W for l,f in forces.items()}
        r['method']='given ground forces on feet in B'
    fc=force_checks(feet,c,forces,W,state['mu'])
    issues.extend(fc['issues'])
    unknown.extend(fc['unknown'])
    fb={l:mv(Q,f) for l,f in forces.items()}
    ext={l:external(poses[l],mounts[l],fb.get(l,ZERO),geom) for l in LEGS}
    r.update(forces_B_N=fb,forces_W_N=forces,force_checks=fc,external_Nm=ext)
    if grav is not None:
        hold={l:sub(grav[l],ext[l]) for l in LEGS}
        reserves={l:tuple(None if b is None else b-abs(t) for b,t in zip(caps,hold[l])) for l in LEGS}
        for l in LEGS:
            for j,left in zip(JOINTS,reserves[l]):
                if left is not None and left < -1e-9:
                    issues.append(l+' '+j+' exceeds entered usable torque')
        r.update(hold_Nm=hold,torque_reserve_Nm=reserves)
    return r


def show(r):
    print('\nSupport {}  |  {}'.format(' '.join(r['support']),r['method']))
    print('COM projection in B = ({:+.3f}, {:+.3f}) mm'.format(*r['projected_com_mm']))
    if 'com_B_mm' in r:
        print('COM height above ground = {:.3f} mm'.format(
            r['com_B_mm'][2]-r['feet_B_mm'][r['support'][0]][2]))
    if r['total_kg'] is not None:
        print('Mass = {:.5g} kg   weight = {:.5g} N'.format(r['total_kg'],r['weight_N']))
    print('CCW hull {}   limiting edge {}   signed margin {:+.3f} mm'.format(
        ' '.join(r['hull']),'-'.join(r['limiting_edge']),r['margin_mm']))
    def triple(t):
        return '  '.join('       ?' if x is None else '{:+8.4f}'.format(x) for x in t)
    if r['shares'] is not None:
        if r['hold_Nm'] is not None:
            print('Torque order h, k, a in N m. Reserve = usable limit minus absolute demand.')
            print('Leg    share      Fz N    hold h      k         a           reserve h    k         a')
            for l in LEGS:
                print('{}  {:7.2%}  {:8.3f}   {}    {}'.format(l,r['shares'].get(l,0.),
                      r['forces_B_N'].get(l,ZERO)[2],triple(r['hold_Nm'][l]),
                      triple(r['torque_reserve_Nm'][l])))
            f=r['force_checks']
            print('Balance residual (N) {}   moment (N m) {}'.format(
                triple(f['residual_N']),triple(f['residual_Nm'])))
        else:
            label='N m' if r['weight_N'] is not None else 'N m per N total robot weight'
            print('Leg    share      Fz N   external torque h, k, a ['+label+']')
            for l,s in r['shares'].items():
                fz='       ?' if r['weight_N'] is None else '{:8.3f}'.format(s*r['weight_N'])
                t=(r['external_Nm'] or r['contact_Nm_per_N_total'])[l]
                print('{}  {:7.2%}  {}   {}'.format(l,s,fz,triple(t)))
    for key,label in [('issues','FLAG'),('notes','Note'),('unknown','Unknown')]:
        for msg in r[key]:
            print(label+'  '+msg)


def read_json(path):
    def unique(items):
        require(len(dict(items))==len(items),'Repeated JSON key')
        return dict(items)
    with open(path,encoding='utf-8') as file:
        return json.load(file,object_pairs_hook=unique)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--test',action='store_true',help='Run all offline checks')
    mode.add_argument('--template',metavar='FILE',help='Create a blank JSON input file')
    mode.add_argument('--model',metavar='FILE',help='Filled measurement file')
    p.add_argument('--support',default='compare',help='all, A, B, compare or a list such as RF,LM,RR')
    p.add_argument('--com-xy',nargs=2,type=float,metavar=('X','Y'),help='Home COM projection in mm, default 0 0')
    p.add_argument('--mass-kg',type=float,help='Total mass for ground loads only at home')
    p.add_argument('--forces',metavar='FILE',help='Given contact forces in B for a single model stance')
    p.add_argument('--json',action='store_true',help='Print machine-readable reports to stdout')
    limits=p.add_mutually_exclusive_group()
    limits.add_argument('--limits',metavar='CSV',help='Measured Step 6 joint limits')
    limits.add_argument('--estimates',action='store_true',help='Use the provisional knee and ankle limits')
    args=p.parse_args()
    try:
        if args.test:
            from test_step7 import run_tests
            from test_statics import run
            run_tests()
            run()
            return 0
        if args.template:
            with open(args.template,'x',encoding='utf-8') as f:
                json.dump(template(),f,indent=2)
                f.write('\n')
            print('Created '+args.template+'. Enter masses and centers before using --model.')
            return 0
        if args.model:
            require(args.com_xy is None and args.mass_kg is None,'A model computes its own mass and COM')
            state=parse(read_json(args.model))
        else:
            state=reference(args.com_xy or (0.,0.),args.mass_kg)
        if args.forces:
            require(args.model and args.support!='compare','Use --forces with --model and one support set')
        forces=read_json(args.forces) if args.forces else None
        if args.forces:
            require(isinstance(forces,dict),'Force file must be an object keyed by supporting legs')
        cases=[LEGS,TRIPOD_A,TRIPOD_B] if args.support=='compare' else [
            SETS.get(args.support,tuple(v.strip().upper() for v in args.support.split(',')))]
        intervals=hip_caps(read_limits(args.limits) if args.limits else (estimates() if args.estimates else {}))
        results=[evaluate(state,s,intervals,forces) for s in cases]
        if args.json:
            print(json.dumps(results,indent=2,allow_nan=False))
        else:
            print('Static snapshot, level body and floor, point contacts. No hardware commands.')
            if args.model is None:
                print('Home geometry only. COM is '+('supplied.' if args.com_xy else 'assumed centered.'))
            if args.estimates:
                print('Hip limits +/-40 deg front and rear, +/-30 middle. Knees and ankles provisional.')
            for r in results:
                show(r)
        return int(any(r['issues'] for r in results))
    except (OSError,TypeError,ValueError,ArithmeticError,csv.Error) as err:
        p.error(str(err))


if __name__=='__main__':
    raise SystemExit(main())
