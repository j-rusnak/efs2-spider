import os,sys,math,random,io,ast,unittest
from contextlib import redirect_stdout
from unittest.mock import patch
import test18 as t
from test18 import w,sit
from test19 import tap,once
from test_tilt20 import up,to_pad,scaled,robot_motion
import fast_hid,rig19,attitude11
from reference import walk20_v2 as baseline20

class Equivalence(unittest.TestCase):
    def test_gyro_rotation_matches_step11(self):
        r=random.Random(71)
        for i in range(10000):
            dt=r.uniform(0,.08)
            v=[r.uniform(-36,36) for k in range(3)]
            if i%4==0:v=[q*1.e-8 for q in v]
            if i%9==0:v=w.ZERO
            old=attitude11.dR(v,dt)
            new=w.gyro_rotation(v,dt)
            self.assertLess(max(abs(x-y) for a,b in zip(old,new) for x,y in zip(a,b)),3.e-15)
    def test_trace_equivalence_738hz(self):
        rigs=[]
        for mod in (w,baseline20):
            m=mod.PadMotion(((1/16,)*3,(1/8192,)*3,w.ZERO))
            m.begin_bias()
            rigs.append(m)
        for k in range(738*6):
            factor=math.sin(k/280.)
            a=to_pad(up(2.6,7.2))
            packet=fast_hid.pack(round(k*3.e6/738.),accel=a,
                            gyro=(2*factor,75*factor,4*factor) if k>=1845 else w.ZERO,k=k%3-1)
            for m in rigs:
                m.feed(packet,k/738.)
                if k==1844:
                    with redirect_stdout(io.StringIO()): self.assertTrue(m.finish_bias())
                self.assertIsNone(m.failure)
            self.assertLess(abs(rigs[0].yaw-rigs[1].yaw),1.e-11)

class Startup(unittest.TestCase):
    exact=True
    def setUp(self):
        t.fixture_case(self)
        self.enterContext(patch.object(t,'hid20',fast_hid))
        self.enterContext(patch.object(rig19,'setup',robot_motion))
    tearDown=t.t.Live.tearDown
    runio=t.IO18.runio
    def delayed(self,mode,seconds=.0415,action=None,cb=None,stop=9.4,code=0):
        trace=[]
        orig_say=w.say
        orig_step=w.Observer.step
        def slowed(*v):
            orig_say(*v)
            if v[0].startswith('IMU | Gyro bias'):
                if cb:cb()
                self.clock.sleep(seconds)
        def recorded(obs,row):
            trace.append((obs.t,row.t))
            return orig_step(obs,row)
        with patch.object(w,'say',slowed),patch.object(w.Observer,'step',recorded):
            out=self.runio(mode,action,stop=stop,code=code)
        for t0,t1 in trace:
            self.assertGreater(t1,t0)
            self.assertLessEqual(t1-t0,.040000001)
            self.assertTrue(any(abs(t0-x-.0003)<1.e-8 for x in self.readlog))
        self.seen=trace
        return out

    def test_user_delay_practice_and_live(self):
        for flag in ['--practice','--live']:
            with self.subTest(flag=flag):
                def act(tm,d,m):
                    self.robot_pose=lambda t:(up(2.1,-.1),w.ZERO)
                    self.padaccel=lambda t:to_pad(up(2.6,7.2))
                    self.padgyro=lambda t:scaled(90. if 7.<=t<8. else 0.,self.padaccel(t))
                    if once(self,tm,6.8):tap(d)
                    if tm>8.2:d.values[1]=96
                out=self.delayed([flag,'--wake'],action=act)
                self.assertIn('Calibration to fresh samples 42.1 ms',out)
                self.assertIn('READY | BODY',out)
                self.assertIn('robot +2.1 / -0.1 | pad +2.6 / +7.2',out)
                self.assertIn('L1 | PAD',out)
                self.assertIn('signal. R1',out)
                self.assertNotIn('IMU FAULT',out)
                self.assertGreater(len(self.seen),100)
                if flag=='--practice':
                    self.assertIn('body LEFT |',out)
                    self.assertFalse(self.raw.frames or self.raw.writes or self.g.high)
                else:
                    self.assertEqual(self.g.high,[24,11])
                    self.assertGreater(self.first,self.seen[0][0]+.3)
                    self.assertGreater(len(self.raw.frames),3)

    def test_validation_delay(self):
        orig=w.still
        def late(rows):
            self.clock.sleep(.0415)
            return orig(rows)
        with patch.object(w,'still',late):
            out=self.delayed(['--practice'],seconds=0.)
            self.assertIn('Calibration to fresh samples 42.1 ms',out)
            self.assertIn('READY | BODY',out)
            self.assertFalse(self.raw.frames or self.g.high)
    def test_after_first_poll_unpowered_retry(self):
        def act(tm,d,m):
            if once(self,tm,5.31): self.clock.t+=.0415
        out=self.delayed(['--live'],action=act,stop=12.9)
        self.assertIn('SETUP | IMU sample gap',out)
        self.assertIn('READY | BODY',out)
        self.assertEqual(self.g.high,[24,11])
        self.assertGreater(self.first,10.)
        self.assertEqual(self.raw.frames,sit.packets(self.z))
    def test_r1_during_delay(self):
        def stop():tap(self.device,309)
        out=self.delayed(['--live'],cb=stop)
        self.assertFalse(self.raw.frames or self.g.high)
        self.assertIn('signal. R1',out)
        self.assertFalse(self.seen)
    def test_late_after_first_power_fails_disarmed(self):
        def act(tm,d,m):
            if self.g.high and 'late' not in self.state:
                self.state['late']=True
                self.clock.t+=.0415
        out=self.delayed(['--live'],action=act,code=1)
        self.assertEqual(self.g.high,[24])
        self.assertNotIn('SETUP |',out)
        self.assertIn('gap',out.lower())
        self.assertFalse(self.raw.frames)
    def test_missing_fresh_pad(self):
        def lost(): self.faultpad='silent'
        out=self.delayed(['--live'],cb=lost,code=1)
        self.assertFalse(self.raw.frames or self.g.high)
        self.assertTrue('No fresh DualSense' in out or 'motion is stale' in out)
    def test_motion_during_sync(self):
        for unit in ('controller','robot'):
            with self.subTest(unit=unit):
                def move():
                    if unit=='controller':self.padgyro=lambda t:(35.,0,0)
                    else:self.gyro=lambda t:25.
                out=self.delayed(['--live'],cb=move,stop=19.,code=1)
                self.assertIn('Startup motion on '+unit,out)
                self.assertFalse(self.raw.frames or self.g.high or self.seen)
    def test_repeated_broken_capture_failure(self):
        def act(tm,d,m):
            if tm>1.:self.clock.t+=.0415
        out=self.delayed(['--live'],action=act,code=1)
        self.assertEqual(out.count('SETUP |'),w.ATTEMPTS-1)
        self.assertIn('IMU sample gap',out)
        self.assertFalse(self.raw.frames or self.g.high)
    def test_clipped_or_bad_i2c_after_calibration(self):
        for fault in ('short','clipped','empty','timeout','error'):
            with self.subTest(fault=fault):
                out=self.delayed(['--live'],cb=lambda:setattr(self,'fault',fault),code=1)
                self.assertFalse(self.raw.frames or self.g.high or self.seen)
                self.assertNotIn('READY | BODY',out)
    def test_42ms_while_walking_keeps_hard_limit(self):
        for opts in (['--practice'],['--live'],['--live','--once']):
            with self.subTest(opts=opts):
                def act(tm,d,m):
                    if once(self,tm,6.8):tap(d)
                    d.values[1]=96 if tm>6.9 else 128
                    # Force an actual 42.1 ms spacing, independent of extra reads.
                    if once(self,tm,7.45):self.clock.t=self.readlog[-1]+.0421
                out=self.delayed(opts,action=act,code=0,stop=10.)
                self.assertIn('BODY fallback',out)
                self.assertIn('WALK |',out)
                self.assertIn('IMU sample gap 42.1 ms.',out)
                self.assertNotIn('SETUP |',out)
                if '--live' in opts:
                    self.assertIn('IMU FAULT',out)
                    self.assertIn('STAND | all feet down',out)
                    self.assertEqual(out.count('WALK |'),1)
                    self.assertIn('signal. R1',out)
                    self.assertLess(max(self.stamps),8.45)
                else:
                    self.assertFalse(self.raw.frames or self.g.high)
