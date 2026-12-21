#!/usr/bin/env python3
"""Step 15 offline clearance checks. Uses the walking controller. No device access."""
import argparse
import sys
from math import degrees
from collections import namedtuple

from loop12 import Controller, DEFAULT, RELEASED, CENTER
from leg_guard15 import Guard, describe, load
from leg_frames import LEGS
from workspace import HIP_NOTE, HIP_DEG, estimates
from statics import require

CASES = (('forward',0.,-1.,0.),('reverse',0.,1.,0.),
         ('left',-1.,0.,0.),('right',1.,0.,0.),
         ('turn-left',0.,0.,-1.),('turn-right',0.,0.,1.),
         ('arc-left',-.45,-.85,-.85),('arc-right',.45,-.85,.85))
GAITS = ('ripple','wave','tripod')
Record = namedtuple('Record','gait case frames nearest hip_room state time')


def simulate(gait, case, settings):
    """Use virtual centered L1, drive, decelerate, land, check release."""
    ctrl=Controller(s=DEFAULT._replace(gait=gait),limits=estimates(),clearance=settings)
    name,lx,ly,rx=case
    pad=CENTER._replace(lx=lx,ly=ly,rx=rx)
    ctrl.step(-.02,RELEASED)
    seen=[]
    lifted=set()
    reserve=180.
    guard=ctrl.check.guard
    worst=None
    for i in range(551):
        t=.02*i
        f=ctrl.step(t,pad if 25<=i<350 else CENTER)
        require(f is not None and len(f.q)==18 and not f.pulses,'Invalid preview frame.')
        if not seen or seen[-1]!=f.state:
            seen.append(f.state)
        lifted.update(ctrl.contacts.air)
        if guard.step_at_min==i+1:
            worst=(f.state,t)
        reserve=min(reserve,min(HIP_DEG[l]-abs(degrees(f.q[l,'h'])) for l in LEGS))
    require(guard.samples==551 and worst is not None,'Incomplete clearance check.')
    require(seen==['STAND','WALK','LAND','STAND'] and set(LEGS)==lifted and not ctrl.contacts.air,
            'Incomplete gait or landing: '+str(seen))
    try:
        ctrl.step(11.02,RELEASED)
    except ValueError as exc:
        if 'L1 released' not in str(exc):
            raise
    require(ctrl.state=='STOP','Release did not stop the simulation.')
    return Record(gait,name,guard.samples,guard.minimum,reserve,*worst)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--all',action='store_true',help='All 3 gaits and 8 commands')
    p.add_argument('--gait',choices=GAITS,default='ripple',help='Single run only')
    p.add_argument('--move',choices=[a[0] for a in CASES],default='forward',help='Single run only')
    args=p.parse_args(argv)
    print('Step 15 | Offline only. No GPIO, I2C, PWM or controller access.')
    print(HIP_NOTE)
    settings=load()
    print(describe(settings))
    neutral={l:(0.,0.,0.) for l in LEGS}
    hit=Guard(settings).check(neutral,neutral,estimates())
    print('Drawing zero | gap bound {:.3f} mm | {} vs {}'.format(hit.reserve,hit.left,hit.right))
    print('Simulated level body, provisional knees and ankles, 50 Hz, 12 mm lift, 6 s cycle.')
    results=[]
    for gait in GAITS if args.all else (args.gait,):
        for case in CASES:
            if not args.all and case[0]!=args.move:
                continue
            try:
                info=simulate(gait,case,settings)
            except ValueError as exc:
                raise ValueError('{} {} | {}'.format(gait,case[0],exc))
            results.append(info)
            print('{:7} {:10} | {:5.2f} mm | {} vs {} | {} at {:.2f} s | hip room {:5.2f} deg'.format(
                gait,case[0],info.nearest.reserve,info.nearest.left,info.nearest.right,
                info.state,info.time,info.hip_room),flush=True)
    print('PASS | {} sequences | {} frames | projected edge gap bound {:.3f} mm | required > {:g} mm'.format(
        len(results),sum(r.frames for r in results),min(r.nearest.reserve for r in results),settings.gap))
    print('All six legs swung and landed in each run. L1 release stopped each simulation.')
    print('Model only. Verify physical envelopes, joint centers and tracking before powered gait.')
    return 0


if __name__=='__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit('Simulation interrupted.')
    except (ValueError, OSError, TypeError, RuntimeError, ArithmeticError, KeyError) as exc:
        sys.exit('REJECTED | '+str(exc))
