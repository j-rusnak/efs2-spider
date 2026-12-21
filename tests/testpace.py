import io
import random
import math
from pathlib import Path
import unittest
import test18 as t
from test18 import w, GAITS, LEGS, ZERO, quiet, f, sit
from contextlib import redirect_stdout
from unittest.mock import patch
import os
from reference import walk18_v1 as old
from boostsweep import timed

class Speed(unittest.TestCase):
    setUp=t.fixture_case
    tearDown=t.t.Live.tearDown
    runio=t.IO18.runio

    def test_neutral_and_old_pace(self):
        for gait in GAITS:
            for xyz in [(0,-1,0),(0,1,0),(-1,0,0),(1,0,0),(0,0,-1),(0,0,1)]:
                self.assertEqual(w.command(*[.14*x for x in xyz]),ZERO)
                slow=w.command(*[.25*x for x in xyz])
                self.assertAlmostEqual(w.distance(slow,old.command(*xyz)),0.)
                self.assertEqual(w.period_frames(gait,slow,w.MAX_TAPS),40)
                self.assertEqual(w.period_frames(gait,slow),40)
                a=w.Walker(w.Check(self.robot),gait,False,quiet)
                b=old.Walker(old.Check(self.robot),gait,False,quiet)
                a.boost(3)
                for i in range(45):
                    a.step(slow)
                    b.step(old.command(*xyz))
                    self.assertEqual(a.frame.counts,b.frame.counts)
    def test_curve(self):
        for g in GAITS:
            for xyz in [(0,-1,0),(1,0,0),(0,0,1),(.6,-.8,-.65)]:
                last=0
                for i in range(140,1001):
                    value=w.command(*[x*i*.001 for x in xyz])
                    amount=w.effort(value)
                    self.assertLessEqual(amount,1.)
                    self.assertLessEqual(math.hypot(*value[:2])+w.RADIUS*abs(value[2]),w.STRIDE+1.e-9)
                    speed=amount/w.period_frames(g,value)
                    if i>140:self.assertGreater(speed,last)
                    last=speed
    def test_half_and_full_steering(self):
        for g in GAITS:
            for xyz in [(0,-1,0),(1,0,0),(0,0,1),(0,0,-1),(-.6,.8,.8)]:
                rates=[]
                for amount in [.25,.5,1.]:
                    cmd=w.command(*(a*amount for a in xyz))
                    duration,check=w.simulated_cycle(self.robot,g,cmd)
                    rates.append(w.effort(cmd)/duration)
                    self.assertGreater(check.guard.minimum.reserve,5)
                self.assertTrue(rates[2]>rates[1]>rates[0])
                self.assertGreater(rates[2]/rates[0],5.5)
    def test_first_and_second_tap_actual_cadence(self):
        for g in GAITS:
            for xyz in [(0,-1,0),(0,0,1)]:
                rates=[timed(self.robot,g,xyz,i,n=5) for i in range(3)]
                for i in range(1,3):
                    self.assertAlmostEqual(rates[i]/rates[i-1],1.05,delta=.009)
    def test_taps_requested_all_gaits(self):
        for g in GAITS:
            for xyz in [(0,-1,0),(0,0,1),(1,1,-1)]:
                cmd=w.command(*xyz)
                for taps in range(w.MAX_TAPS):
                    self.assertAlmostEqual(w.period_frames(g,cmd,taps)/w.period_frames(g,cmd,taps+1),1.05)
        sim=w.Walker(w.Check(self.robot),'wave',False,quiet)
        sim.boost(200)
        self.assertEqual(sim.taps,w.MAX_TAPS)
        self.assertEqual(sim.frame.counts,self.z)
        self.assertEqual(w.Walker(w.Check(self.robot),'wave',False,quiet).taps,0)
    def test_brief_held_and_double_taps(self):
        def action(tm,d,master):
            if 2.15<tm<2.65:
                if 1 not in self.state:
                    self.state[1]=1;d.events.append(f.event(305,1))
                d.keys.add(305)
                d.events.append(f.event(305,2))
            if tm>2.65 and 2 not in self.state:
                self.state[2]=1;d.keys.discard(305);d.events.append(f.event(305,0))
            if tm>2.77 and 3 not in self.state:
                self.state[3]=1;d.events.extend([f.event(305,1),f.event(305,0)])
            if tm>3.1 and 4 not in self.state:
                self.state[4]=1;d.events.extend([f.event(305,1),f.event(305,0)]*2)
        out=self.runio(['--live'],action,stop=4.)
        self.assertIn('105.00%',out)
        self.assertIn('110.25%',out)
        self.assertIn('121.55%',out)
        self.assertEqual(out.count('X | requested'),3)
        self.assertEqual(self.raw.frames,sit.packets(self.z))
    def test_combo_at_speed_and_cancel(self):
        def action(tm,d,master):
            if tm>2.2:d.values[1]=0
            if tm>2.9 and not self.state:
                self.state[1]=1
                d.events.extend([f.event(305,1),f.event(305,0),f.event(306,1),f.event(306,0)])
            if tm>3.4:d.values[2]=0
            if tm>5.2:d.events.extend([f.event(305,1),f.event(309,1),f.event(309,0)])
        out=self.runio(['--live'],action,stop=6.,noisy=True)
        self.assertIn('105.00%',out)
        self.assertEqual(out.count('X | requested'),1)
        self.assertIn('GAIT | RIPPLE',out)
        self.assertIn('signal. R1',out)
    def test_unchanged_live_data(self):
        def action(tm,d,master):
            if 2.1<tm<6.5:d.values[0]=255
            if tm>2.28 and not self.state:
                self.state[1]=1;d.events.extend([f.event(305,1),f.event(305,0)]*5)
        last=w.HIP.read_bytes()
        log=self.runio(['--live','--gait','tripod'],action,stop=7.1)
        self.assertIn('127.63%',log)
        self.assertEqual(last,w.HIP.read_bytes())
    def test_rate_limit_reversal_gait_changes(self):
        rng=random.Random(965)
        for gait in GAITS:
            sim=w.Walker(w.Check(self.robot),gait,False,quiet)
            sim.boost(w.MAX_TAPS)
            prev=sim.frame
            for i in range(1700):
                if i%11==0:
                    a=rng.random()*2*math.pi
                    cmd=w.command(math.cos(a),math.sin(a),rng.choice([-1,0,1,0,0]))
                if i%149==0:cmd=ZERO
                frame=sim.step(cmd,1 if i%47==0 else 0)
                if frame:
                    for key in frame.q:
                        joint='.'.join(key)
                        self.assertLessEqual(abs(w.deg(frame.q[key]-prev.q[key])),3.)
                        self.assertLessEqual(abs(frame.counts[joint]-prev.counts[joint]),math.ceil(3.*abs(self.robot.slope[joint])))
                    for l in LEGS:
                        self.assertTrue(w.within(ZERO,l,sim.feet[l]))
                    prev=frame
            for i in range(350):sim.step(home=True)
            self.assertEqual(sim.state,'PARKED')
            self.assertEqual(sim.frame.counts,self.z)
            self.assertGreater(sim.check.guard.minimum.reserve,5.)
    def test_peak_selection(self):
        c=w.Capture()
        for i in range(8):
            self.assertEqual(c.take(w.command(0,-(.18+.1*i),0),i*.025),ZERO)
        self.assertEqual(c.take(w.command(0,-1.,0),.20),w.command(0,-1,0))
        self.assertEqual(c.take(w.command(0,0,.25),.4),ZERO)
        self.assertEqual(c.take(ZERO,.425),w.command(0,0,.25))
    def test_changing_x_no_retarget(self):
        sim=w.Walker(w.Check(self.robot),'ripple',False,quiet)
        cmd=w.command(0.,-1.,0.)
        sim.step(cmd); end=sim.end.copy(); initial=sim.slot
        sim.boost(4)
        while sim.active:
            sim.step(cmd)
            self.assertEqual(sim.slot,initial)
            self.assertEqual(sim.end,end)
        while not sim.active:sim.step(cmd)
        self.assertLess(sim.slot,initial)
    def test_unchanged_hip_and_custom_preview(self):
        self.assertEqual(w.hip_scale(self.hh,self.d),old.hip_scale(self.hh,self.d))
        buf=io.StringIO()
        with redirect_stdout(buf):w.preview(self.robot)
        self.assertEqual(buf.getvalue().count('100%'),3)
        self.assertIn('54.0 mm',buf.getvalue())
