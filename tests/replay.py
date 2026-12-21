"""Inject wall-time costs into mock PCA, IMU, controller and kinematics, never access real hardware."""
import io,math,unittest,random
from contextlib import ExitStack
from unittest.mock import patch
import fast_hid, test18 as t, rig19
from test18 import w
from test19 import tap,once
from test_tilt20 import up,to_pad,scaled
from reference import walk20_v3 as v3
class Bench(unittest.TestCase):
    setUp=t.fixture_case
    tearDown=t.t.Live.tearDown
    runio=t.IO18.runio
    exact=True
    def exercise(self,mod,flag='--live',costs=(.0008,.0036,.005,.004),restrict='walk',stop=13.0,act=None,options=None,code=0):
        byte,block,planning,radio=costs
        setup=rig19.setup
        def init(case,raw,clock):
            setup(case,raw,clock)
            def timed(f,cost):
                def call(a,r,*args):
                    if a in [0x40,0x41] and clock.t>self.since:clock.t+=cost
                    return f(a,r,*args)
                return call
            raw.read_byte_data=timed(raw.read_byte_data,byte)
            raw.read_i2c_block_data=timed(raw.read_i2c_block_data,block)
            raw.write_i2c_block_data=timed(raw.write_i2c_block_data,block)
        self.since={'walk':7.,'start':4.8,'idle':6.8}[restrict]
        sample=mod.Radio.sample
        def pad(p,hip=False):
            if self.clock.t>self.since:self.clock.t+=radio
            return sample(p,hip)
        orig=mod.Walker.step
        def plan(sim,*a,**kw):
            if self.clock.t>self.since and (sim.active or any(a[0])):self.clock.t+=planning
            return orig(sim,*a,**kw)
        def action(tm,d,m):
            if once(self,tm,6.85):tap(d)
            if restrict!='idle' and 7.1<tm<stop-1.5:d.values[1]=35
            else:d.values[1]=128
            if act:act(tm,d,m)
        with patch.object(t,'w',mod),patch.object(t,'hid20',fast_hid),patch.object(mod,'HIP',w.HIP),patch.object(rig19,'setup',init),patch.object(mod.Radio,'sample',pad),patch.object(mod.Walker,'step',plan):
            result=self.runio([flag,'--wake']+(options or []),action,stop=stop,code=code)
        self.deltas=[(b-a)*1000 for a,b in zip(self.readlog,self.readlog[1:]) if a>self.since]
        return result
    def runTest(self):
        for tag,costs in [('walk',(.0011,.0045,.006,.004)),('start',(.0011,.0045,.006,.004)),('walk',(.00085,.0039,.006,.003)),('idle',(.0020,.007,0,.006))]:
            for mod in (v3,w):
                out=self.exercise(mod,restrict=tag,costs=costs)
                print(tag,mod.__name__,costs,round(max(self.deltas),2),'ms',len(self.raw.frames),'writes',flush=True)
                print('\n'.join(x for x in out.splitlines() if any(s in x for s in ['FAULT','Ended |','TIMING','SAMPLES','CYCLE |','LONGEST','PEAK'])))
if __name__=='__main__':unittest.main()
