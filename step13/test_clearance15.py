#!/usr/bin/env python3
"""Offline model tests. All artificial commands and maps stay in memory."""
from itertools import combinations, product
import json
from math import radians, hypot, sqrt, degrees
from pathlib import Path
from random import Random
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import leg_guard15 as lg
from leg_frames import LEGS
from workspace import HIP_DEG, JOINTS, hip_caps, estimates, template, read_limits
from servo12 import keys, FrameCheck, tick_angle, Channel
from loop12 import Controller, RELEASED, CENTER
from spider_math_hip import MOUNTS, G, body_fk
import jetson12 as hw


def pose(**updates):
    return {leg:tuple(map(radians,updates.get(leg,(0.,0.,0.)))) for leg in LEGS}


def flat(p):
    return {(leg,j):v for leg,angles in p.items() for j,v in zip(JOINTS,angles)}


def mid(a,b,f=.5):
    return {l:tuple(x+(y-x)*f for x,y in zip(a[l],b[l])) for l in LEGS}


class TestClearance(unittest.TestCase):
    def setUp(self):
        self.guard=lg.Guard(lg.DEFAULT_PROFILE)
        self.zero=pose()

    def test_travel(self):
        for l in LEGS:
            cap=30 if l in ('LM','RM') else 40
            self.assertEqual(HIP_DEG[l],cap)
            key=(l,'h')
            self.assertEqual(hip_caps({key:(-1.9,1.9)})[key],(-radians(cap),radians(cap)))
            self.assertEqual(hip_caps({key:(-.24,.35)})[key],(-.24,.35))
            for sign in (-1,1):
                p=pose(**{l:(sign*cap,0,0)})
                self.guard.check(p,p)
                p=pose(**{l:(sign*(cap+.0001),0,0)})
                with self.assertRaisesRegex(ValueError,l+'.h travel'):
                    self.guard.check(p,p)
        with self.assertRaises(ValueError):
            hip_caps({('RM','h'):(1.5,1.6)})
        with self.assertRaises(ValueError):
            hip_caps({('LR','h'):(float('nan'),1.)})
        with TemporaryDirectory() as d:
            p=str(Path(d)/'example.csv')
            template(p,True)
            self.assertEqual(read_limits(p),estimates())

    def test_segment_interior_degenerate_and_parallel(self):
        for a,b,c,d,x in [
            ((0,0,0),(2,0,0),(1,-1,0),(1,1,0),0),
            ((0,0,0),(2,0,0),(1,-1,3),(1,1,3),3),
            ((0,1,0),(0,1,0),(0,0,0),(0,4,0),0),
            ((0,0,0),(0,0,0),(2,2,1),(2,2,1),3),
            ((0,1,0),(0,2,0),(0,3,0),(0,4,0),1),
            ((0,1,0),(0,3,0),(2,2,0),(2,4,0),2),
            ((0,0,0),(10,0,0),(2,-1.e-10,0),(5,1.e-10,0),0)]:
            for p,q,r,s in ((a,b,c,d),(b,a,d,c),(d,c,a,b)):
                self.assertAlmostEqual(lg.segment_distance(p,q,r,s),x,places=8)

    def test_points_match_robot(self):
        for l in LEGS:
            for q in ((0.,0.,0.),(.3,.18,.9),(-.4,.4,-.21)):
                nodes=lg.joint_points(MOUNTS[l],q)
                for x,y in zip(nodes[-1],body_fk(MOUNTS[l],q)):
                    self.assertAlmostEqual(x,y)
                xy=lg.footprint(MOUNTS[l],q)
                self.assertEqual([n[:2] for n in nodes[:3]],[n[:2] for n in xy[:3]])
                self.assertAlmostEqual(hypot(xy[3][0]-nodes[3][0],xy[3][1]-nodes[3][1]),abs(G.dy))

    def test_nominal_and_extra_gap(self):
        self.assertEqual(len(lg.PAIRS),15)
        hit=self.guard.check(self.zero,self.zero)
        self.assertAlmostEqual(hit.reserve,hypot(90,24)-70)
        self.assertEqual(self.guard.step_at_min,1)
        for r in ((hypot(90,24)-5)/2.,44.1):
            wide=lg.Guard(lg.profile([r]*3,5,[0]*3))
            with self.assertRaisesRegex(ValueError,'clearance rejected'):
                wide.check(self.zero,self.zero)
            self.assertEqual(wide.samples,0)

    def test_brute_force_broad_phase_and_sweep(self):
        rng=Random(1515)
        for _ in range(50):
            u={l:tuple(rng.uniform(-.49,.49) for _ in range(3)) for l in LEGS}
            v={l:tuple(x+rng.uniform(-.02,.02) for x in q) for l,q in u.items()}
            p={l:lg.footprint(MOUNTS[l],u[l]) for l in LEGS}
            r=self.guard.envelope
            expected=min(lg.segment_distance(p[a][i],p[a][i+1],p[b][j],p[b][j+1])-r[i]-r[j]
                         for a,b in combinations(LEGS,2) for i,j in product(range(3),repeat=2))
            self.assertAlmostEqual(self.guard.evaluate(u,u).reserve,expected)
            mixed={l:tuple(rng.uniform(x,y) for x,y in zip(u[l],v[l])) for l in LEGS}
            self.assertLessEqual(self.guard.evaluate(u,v).reserve,
                                 self.guard.evaluate(mixed,mixed).reserve+1.e-8)

    def test_only_midpath_collides(self):
        # Both end poses pass. A linear move in joint coordinates overlaps at halfway.
        u=pose(LF=(28,0,0),LM=(-23,0,0))
        v=pose(LF=(28,70,89),LM=(-23,70,89))
        self.assertGreater(self.guard.check(u,u,estimates()).reserve,5.)
        self.assertGreater(self.guard.check(v,v,estimates()).reserve,5.)
        middle=mid(u,v)
        self.assertLess(self.guard.evaluate(middle,middle,estimates()).distance,70.)
        with self.assertRaisesRegex(ValueError,'clearance rejected'):
            self.guard.check(u,v,estimates())
        self.assertEqual(self.guard.samples,2)

    def test_non_synchronized_motion(self):
        u=pose(LF=(40,0,0))
        v=pose(LM=(-30,0,0))
        self.guard.check(u,u)
        self.guard.check(v,v)
        self.assertLess(self.guard.evaluate(dict(u,LM=v['LM']),dict(u,LM=v['LM'])).reserve,0)
        with self.assertRaisesRegex(ValueError,'clearance rejected'):
            self.guard.check(u,v)

    def test_frame_retains_last_accepted(self):
        check=FrameCheck(clearance=lg.DEFAULT_PROFILE)
        z=flat(self.zero)
        check.check(z,.02)
        bad=pose(LF=(40,0,20),LM=(-30,0,20))
        self.assertLess(self.guard.evaluate(bad,bad,estimates()).distance,24.)
        with self.assertRaisesRegex(ValueError,'clearance rejected'):
            check.check(flat(bad),.02)
        with self.assertRaisesRegex(ValueError,'outside guarded'):
            check.check(flat(pose(RM=(30.01,0,0))),.02)
        self.assertEqual(check.prev,z)
        self.assertEqual(check.guard.samples,1)
        self.assertEqual(check.peak_speed,0)

    def test_tick_rounding_both_directions(self):
        # Artificial very high rate limits isolate the final quantized-angle check.
        for left,right in [(200,400),(400,200)]:
            channels={key:Channel(64+i//10,i%10,121,-55,left,300,55,right,1.e5,1.e8)
                      for i,key in enumerate(keys())}
            check=FrameCheck(channels=channels,clearance=lg.DEFAULT_PROFILE)
            check.check(flat(self.zero),.02)
            self.assertAlmostEqual(degrees(tick_angle(channels['RM','h'],300+(right-300)*.55)),30.25)
            with self.assertRaisesRegex(ValueError,'RM.h travel'):
                check.check(flat(pose(RM=(30,0,0))),.02)
            self.assertEqual(check.rounded,flat(self.zero))
            self.assertEqual(check.guard.samples,1)

    def test_missing_nan_uncertainty(self):
        for b in (dict(self.zero,LF=(0,float('nan'),0)),dict(self.zero,RM=(0.,0.)),{}):
            with self.assertRaises(ValueError):
                self.guard.check(self.zero,b)
        g=lg.Guard(lg.profile([35]*3,5,[.2]*3,True))
        g.require_measured()
        near=pose(LM=(29.9,0,0))
        with self.assertRaisesRegex(ValueError,'LM.h travel'):
            g.check(near,near)
        self.assertLess(g.evaluate(self.zero,self.zero).reserve,self.guard.evaluate(self.zero,self.zero).reserve)

    def test_terminal_stop(self):
        c=Controller(clearance=lg.profile([45]*3,5,[0]*3))
        c.step(-.02,RELEASED)
        with self.assertRaisesRegex(ValueError,'clearance rejected'):
            c.step(0.,CENTER)
        self.assertEqual(c.state,'STOP')
        self.assertIsNone(c.check.prev)
        with self.assertRaisesRegex(ValueError,'Stopped'):
            c.step(.02,CENTER)

    def test_no_pwm_before_verification(self):
        c=Controller(clearance=lg.DEFAULT_PROFILE)
        with self.assertRaisesRegex(ValueError,'Full-body PWM blocked'):
            hw.live(SimpleNamespace(write_pwm=True,bench=None),c,None)

    def test_profile(self):
        with TemporaryDirectory() as d, patch.object(lg,'PROFILE',Path(d)/'test.json'):
            self.assertEqual(lg.load(),lg.DEFAULT_PROFILE)
            info=lg.template()
            good=dict(info,tracking_error_deg=[.3,.2,.1],verified_on_assembly=True)
            for bad in (info,dict(good,dimensions_mm={}),dict(good,min_gap_mm=4),
                        dict(good,radii_mm=[35,34,35]),dict(good,tracking_error_deg=[0,.2,.1]),
                        dict(good,tracking_error_deg=[.3,.2,float('nan')])):
                lg.PROFILE.write_text(json.dumps(bad))
                with self.assertRaises(ValueError):
                    lg.load()
            lg.PROFILE.write_text(json.dumps(good))
            lg.Guard().require_measured()


if __name__=='__main__':
    unittest.main(verbosity=2)
