"""Synthetic DualSense HID and MPU samples. No physical or network access."""
import io, math, os, random, struct, unittest
from contextlib import redirect_stdout
from unittest.mock import patch
import test18 as t
import rig19
from test18 import w, sit
from test19 import tap, once

def up(roll,pitch):
    return w.rpy(w.rad(roll),w.rad(pitch),0.)[2]

def to_pad(v):
    return (-v[1],v[2],-v[0])

def scaled(k,v):
    return tuple(k*x for x in v)

def robot_motion(self,raw,clock):
    original(self,raw,clock)
    read=raw.read_i2c_block_data
    def tilt(addr,reg,n):
        b=read(addr,reg,n)
        if addr==self.imu_addr and hasattr(self,'robot_pose'):
            x,y,z,temp,wx,wy,wz=struct.unpack('>7h',bytes(b))
            accel,gyro=self.robot_pose(self.readlog[-1])
            a=tuple(round(17445*v) + e for v,e in zip(accel,[x,y,0]))
            rates=tuple(round(131*v) + e for v,e in zip(gyro,[wx,wy,wz]))
            b=list(struct.pack('>7h',*(a+(temp,)+rates)))
        return b
    raw.read_i2c_block_data=tilt
original=rig19.setup

class TiltMath(unittest.TestCase):
    def test_projection_tilt_invariance(self):
        r=random.Random(900)
        for i in range(5000):
            roll,pitch,yaw=r.uniform(-180,180),r.uniform(-69,69),r.uniform(-180,180)
            R=w.rpy(*map(w.rad,[roll,pitch,yaw]))
            self.assertTrue(w.can_align(scaled(1.0647,R[2])))
            self.assertAlmostEqual(w.floor_heading(R),w.rad(yaw),places=10)
    def test_vertical_projected(self):
        for p in [-90,-88,-71,71,88,90]:
            R=w.rpy(.3,w.rad(p),-1.2)
            self.assertFalse(w.can_align(R[2]))
            self.assertIsNone(w.floor_heading(R))
        self.assertRaises(ValueError,w.floor_heading,((float('nan'),0,0),(0,1,0),(0,0,1)))
    def test_real_mount_nonzero(self):
        from rigid import mv,tr
        import attitude11 as att
        for roll,pitch in ((0,20),(-25,7),(20,30)):
            mount=w.rpy(w.rad(.2),w.rad(-.28),.26)
            measured=mv(tr(mount),up(roll,pitch))
            self.assertTrue(w.can_align(mv(mount,measured)))
            raw=tuple(round(v*16384) for v in measured)
            o=w.Observer(att.Cal(w.ZERO,measured,0.,0,2,250),R_BI=mount,max_dt=.04)
            for i in range(1,101):
                s=att.Raw(i/100.,raw,tuple(round(v*131*90) for v in measured),2,250)
                R=o.step(s).R
            self.assertAlmostEqual(w.deg(w.floor_heading(R)),90.,delta=.03)

class TiltIO(unittest.TestCase):
    exact=True
    def setUp(self):
        t.fixture_case(self)
        self.enterContext(patch.object(rig19,'setup',robot_motion))
    tearDown=t.t.Live.tearDown
    runio=t.IO18.runio

    def runpair(self,ar,ap,robot,pad,mode='--practice'):
        def act(tm,d,m):
            self.robot_pose=lambda ts:(ar,scaled(robot if 7<=ts<8 else 0.,ar))
            self.padaccel=lambda ts:to_pad(ap)
            self.padgyro=lambda ts:to_pad(scaled(pad if 7<=ts<8 else 0.,ap))
            if once(self,tm,6.75):tap(d)
            if tm>8.1:d.values[1]=96
        return self.runio([mode,'--wake'],act,stop=9.3)

    def test_two_different_tilts_and_yaws(self):
        for robot,pad,label in ((0,0,'FORWARD'),(0,90,'LEFT'),(90,0,'RIGHT'),(90,90,'FORWARD'),(-90,90,'BACK')):
            with self.subTest(robot=robot,pad=pad):
                out=self.runpair(up(12,-9),up(-23,58),robot,pad)
                self.assertIn('TILT | roll / pitch in deg | robot +12.0 / -9.0 | pad -23.0 / +58.0',out)
                self.assertIn('body '+label+' |',out)
                self.assertNotIn('IMU FAULT',out)
                self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)

    def test_tilted_live_stand_and_walk(self):
        out=self.runpair(up(-4,5),up(60,-40),45,90,'--live')
        self.assertEqual(self.g.high,[24,11])
        self.assertIn('WALK |',out)
        self.assertIn('signal. R1',out)
        self.assertGreater(len(self.raw.frames),3)
        self.assertNotIn('HOLD |',out)

    def test_tilted_pad_check(self):
        a=to_pad(up(32,-57))
        def act(tm,d,m):
            self.padaccel=lambda t:a
            self.padgyro=lambda t:scaled(90. if 3.5<=t<4.5 else 0.,a)
        out=self.runio(['--pad-check'],act,stop=5.3)
        self.assertIn('READY |',out)
        self.assertIn('Controller yaw  +90.',out)
        self.assertFalse(self.g.high or self.hw)

    def test_independent_tilt_change_while_driving(self):
        # Both start at different angles. Remove the robot pitch by 8s,
        # pitch the pad by 25 deg, then rotate only the pad while holding up.
        def act(tm,d,m):
            def rb(t):
                p=12-12*min(1,max(0,t-7))
                return up(0,p),(0,-12 if 7<=t<8 else 0.,0)
            def pa(t):
                return up(0,30+25*min(1,max(0,t-7)))
            self.robot_pose=rb
            self.padaccel=lambda t:to_pad(pa(t))
            self.padgyro=lambda t:to_pad((0,25,0) if 7<=t<8 else scaled(90. if 8.5<=t<9.5 else 0.,pa(t)))
            if once(self,tm,6.75):tap(d)
            if tm>6.9:d.values[1]=96
        out=self.runio(['--practice'],act,stop=10.2)
        self.assertIn('body FORWARD |',out)
        self.assertIn('body FORWARD-LEFT |',out)
        self.assertIn('body LEFT |',out)
        self.assertNotIn('HOLD |',out)
        self.assertEqual(out.count('WALK |'),1)

    def test_start_vertical_reposition(self):
        for side in ('robot','pad','pad-only'):
            with self.subTest(side=side):
                def act(tm,d,m):
                    if side=='robot':
                        self.robot_pose=lambda t:(up(0,90 if t<5.9 else 6),w.ZERO)
                    else:
                        self.padaccel=lambda t:to_pad(up(0,-90 if t<5.9 else 40))
                out=self.runio(['--pad-check' if side=='pad-only' else '--live'],act,stop=13.25)
                self.assertIn('WAIT |',out)
                self.assertIn('READY |',out)
                self.assertIn('signal. R1',out)
                if side=='pad-only':
                    self.assertFalse(self.hw)
                else:
                    self.assertGreater(self.first,8.)
                    self.assertEqual(self.raw.frames,sit.packets(self.z))

    def test_vertical_stays_alive_unpowered_until_R1(self):
        for side in ('robot','pad','overturned'):
            with self.subTest(side=side):
                def act(tm,d,m):
                    if side=='robot':
                        self.robot_pose=lambda t:(up(0,-90),w.ZERO)
                    elif side=='overturned':
                        self.robot_pose=lambda t:(up(165,0),w.ZERO)
                    else:
                        self.padaccel=lambda t:to_pad(up(0,90))
                out=self.runio(['--live'],act,stop=16.)
                self.assertNotIn('READY |',out)
                self.assertIn('WAIT |',out)
                self.assertIn('signal. R1',out)
                self.assertFalse(self.g.high or self.raw.frames)

    def test_moving_through_near_vertical_pauses_then_recovers(self):
        def axis(t):
            p=90*(min(1.,max(0.,t-7.1))-min(1.,max(0.,t-8.5)))
            speed=90 if 7.1<=t<8.1 else -90 if 8.5<=t<9.5 else 0
            return up(0,p),(0,speed,0)
        for mode in (['--practice'],['--live'],['--live','--once']):
            for side in ('controller','robot'):
                with self.subTest(mode=mode,side=side):
                    def act(tm,d,m):
                        self.robot_pose=axis if side=='robot' else lambda t:(up(0,0),w.ZERO)
                        if side=='controller':
                            self.padaccel=lambda t:to_pad(axis(t)[0])
                            self.padgyro=lambda t:to_pad(axis(t)[1])
                        if once(self,tm,6.75):tap(d)
                        d.values[1]=96 if 6.9<tm<10.1 or 10.7<tm<11.5 else 128
                    out=self.runio(mode,act,stop=18.)
                    self.assertIn('HOLD | '+side,out)
                    self.assertIn('Heading restored | PAD',out)
                    self.assertNotIn('IMU FAULT',out)
                    self.assertEqual(out.count('WALK |'),2)
                    self.assertIn('signal. R1',out)
                    self.assertFalse([t for t in self.stamps if 9.1<t<10.7])
                    if '--once' in mode:
                        self.assertEqual(out.count('CYCLE |'),1)
                    self.assertLess(out.index('HOLD |'),out.index('Heading restored'))
                    self.assertLess(out.index('Heading restored'),out.rindex('WALK |'))

    def test_r1_even_while_waiting_after_tilt(self):
        def act(tm,d,m):
            self.padaccel=lambda t:to_pad(up(0,90*min(1.,max(0.,t-7.1))))
            self.padgyro=lambda t:to_pad((0,90 if 7.1<=t<8.1 else 0.,0))
            if once(self,tm,6.75):tap(d)
            if tm>6.9:d.values[1]=96
            if once(self,tm,8.3):
                self.frames_at_stop=len(self.raw.frames)
                tap(d,309)
        out=self.runio(['--live'],act,stop=10.)
        self.assertIn('HOLD | controller',out)
        self.assertIn('signal. R1',out)
        self.assertEqual(self.frames_at_stop,len(self.raw.frames))

    def test_opposite_pitch_pair(self):
        for r,p,expected in [(0,0,'FORWARD'),(0,90,'LEFT'),(90,90,'FORWARD'),(90,0,'RIGHT')]:
            out=self.runpair(up(-12,9),up(23,-58),r,p)
            self.assertIn('body '+expected+' |',out)
            self.assertNotIn('IMU FAULT',out)
            self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)

    def test_full_reverse_after_interrupted_once(self):
        for gait in ['tripod','ripple','wave']:
            with self.subTest(gait=gait):
                def sim(tm,d,m):
                    if once(self,tm,6.67): tap(d)
                    if 6.88<tm<9.9:d.values[1]=0
                    elif 10.5<tm<11.2:d.values[1]=255
                    else:d.values[1]=128
                    def pitch(t):
                        return 90*(min(1.,max(0.,t-7.15))-min(1.,max(0.,t-8.25)))
                    self.padaccel=lambda t:to_pad(up(0,pitch(t)))
                    self.padgyro=lambda t:to_pad((0,90 if 7.15<=t<8.15 else -90 if 8.25<=t<9.25 else 0,0))
                out=self.runio(['--live','--once','--gait',gait],sim,stop=22.)
                self.assertIn('HOLD | controller',out)
                self.assertIn('Heading restored | PAD',out)
                self.assertIn('signal. R1',out)
                self.assertIn('CYCLE | '+gait.upper(),out)
                self.assertTrue(out.index('Heading restored')<out.rindex('CYCLE |'))
                self.assertFalse([t for t in self.stamps if 8.9<t<10.5])
                self.assertEqual({(a,r):v for a,r,v in self.raw.frames},{(a,r):v for a,r,v in sit.packets(self.z)})
                if gait=='ripple':self.assertIn('RECOVERY |',out)
