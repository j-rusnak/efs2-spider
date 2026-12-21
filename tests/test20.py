import unittest,io,math,random,struct
import test18 as t
from test18 import w,sit,f,quiet
from test19 import tap,once
from hid20 import pack,sign,feature
from unittest.mock import patch
from contextlib import redirect_stdout

class Frame(unittest.TestCase):
    def test_left_up_cardinals(self):
        m=w.DriveMode(quiet); m.update(1,True)
        for pad,bot,x,y in [(90,0,0,1),(0,90,0,-1),(270,0,0,-1),(90,90,1,0),(-90,90,-1,0),(0,0,1,0),(180,0,-1,0)]:
            a=m.resolve((1.,0.,1.),w.rad(bot),w.rad(pad))
            self.assertLess(w.distance(a,(x,y,1.)),1.e-8)
    def test_both_moving(self):
        r=random.Random(405)
        m=w.DriveMode(quiet); m.update(1,True)
        for i in range(5000):
            p,b=r.uniform(-15,15),r.uniform(-23,23)
            cmd=w.command(*(r.uniform(-1,1) for j in range(3)))
            a=m.resolve(cmd,b,p)
            self.assertLess(w.distance(w.rz(b,a),w.rz(p,cmd)),1.e-8)
            self.assertAlmostEqual(w.effort(a),w.effort(cmd))
            self.assertEqual(a[2],cmd[2])
            self.assertEqual(m.resolve(w.ZERO,b,p),w.ZERO)
    def test_wrap(self):
        m=w.DriveMode(quiet)
        self.assertAlmostEqual(w.deg(m.relative(w.rad(179),w.rad(-179))),2.)
        self.assertAlmostEqual(w.deg(m.relative(w.rad(-179),w.rad(179))),-2.)
    def test_zero_and_toggle_preserve_alignment(self):
        m=w.DriveMode(quiet)
        m.recenter(.4,.6,True)
        m.update(1,True)
        self.assertAlmostEqual(m.relative(.4,.6),0.)
        m.recenter(3.,-2.,False)
        m.update(1,True)
        self.assertEqual(m.resolve((4.,2.,3.),1.,.2),(4.,2.,3.))
        m.update(1,True)
        self.assertAlmostEqual(m.relative(.6,1.2),.4)
    def test_toggle_cancel(self):
        m=w.DriveMode(quiet)
        m.update(1,False)
        self.assertFalse(m.field)
        m.update(1,False)
        m.update(0,True)
        self.assertFalse(m.field or m.pending)
        m.update(2,True)
        self.assertFalse(m.field)
    def test_pad_factory(self):
        def ioctl(fd,req,buff,flag):
            buff[:]=feature((15,17,18))
            return 41
        with patch.object(w.fcntl,'ioctl',ioctl),redirect_stdout(io.StringIO()):
            gs,scale,offs=w.pad_scales(17)
        self.assertEqual(gs,(1./15,1./17,1./18))
        self.assertEqual(scale,(1./8192,)*3)
        self.assertEqual(offs,(0.,)*3)
    def test_clock_wrap_pitch_yaw(self):
        for tilt in (0,15,-24,32):
            p=w.PadMotion(((1/16,)*3,(1/8192,)*3,w.ZERO))
            sn=math.sin(w.rad(tilt));cs=math.cos(w.rad(tilt))
            nos=(0.,cs,sn)
            p.begin_bias()
            for i in range(876):
                h=90 if i>625 else 0.
                pkt=pack((2**32-8400000)+i*12000,accel=nos,gyro=(0.,h*cs,h*sn),k=i%3-1)
                p.feed(pkt,i/250.)
                if i==625:
                    with redirect_stdout(io.StringIO()):p.finish_bias()
            self.assertIsNone(p.failure)
            self.assertAlmostEqual(w.deg(p.yaw),90.,delta=.4)
    def test_rotate_about_right_only(self):
        p=w.PadMotion(((1/16,)*3,(1/8192,)*3,w.ZERO));p.begin_bias()
        for i in range(901):
            h=25 if i>625 else 0.
            q=w.rad(max(i-625,0)*.004*h)
            pkt=pack(i*12000,accel=(0.,math.cos(q),-math.sin(q)),gyro=(h,0,0),k=i%3-1)
            p.feed(pkt,i/250.)
            if i==625:
                with redirect_stdout(io.StringIO()):p.finish_bias()
        self.assertIsNone(p.failure)
        self.assertAlmostEqual(w.deg(p.yaw),0.,delta=.1)
    def test_repeat_frame(self):
        p=w.PadMotion(((1/16,)*3,(1/8192,)*3,w.ZERO))
        self.assertTrue(p.feed(pack(42),0.))
        self.assertFalse(p.feed(pack(42),.01))
        self.assertEqual(p.fresh,0.)

class Bluetooth(unittest.TestCase):
    setUp=t.fixture_case
    tearDown=t.t.Live.tearDown
    exact=True
    runio=t.IO18.runio
    def test_both_turning(self):
        for controller,robot,expected in [(90,0,'LEFT'),(-90,0,'RIGHT'),(90,90,'FORWARD'),(-90,90,'BACK'),(180,90,'LEFT'),(45,-45,'LEFT')]:
            with self.subTest(controller=controller,robot=robot):
                def action(t,d,m):
                    self.gyro=lambda t:robot if 7.<=t<8. else 0.
                    self.padgyro=lambda t:(0,controller if 7.<=t<8. else 0.,0.)
                    if once(self,t,6.7):tap(d)
                    if t>8.1:d.values[1]=96
                out=self.runio(['--practice'],action,stop=9.)
                self.assertIn('body '+expected+' |',out)
                self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)
    def test_rotate_while_holding_up(self):
        def action(t,d,m):
            if once(self,t,6.7):tap(d)
            self.padgyro=lambda time:(0.,90. if 7.6<=time<9.6 else 0.,0.)
            d.values[1]=96 if 7.<t<10.5 else 128
        out=self.runio(['--practice'],action,stop=11.)
        idx=[out.index('body '+s+' |') for s in ('FORWARD','FORWARD-LEFT','LEFT','BACK-LEFT','BACK')]
        self.assertEqual(idx,sorted(idx))
        self.assertEqual(out.count('L1 | PAD'),1)
        self.assertEqual(out.count('WALK |'),1)
    def test_controller_rotation_only(self):
        def action(t,d,m):
            if once(self,t,6.75):tap(d)
            self.padgyro=lambda time:(0.,100. if 7.<time<11. else 0.,0.)
        out=self.runio(['--live'],action,stop=12.)
        self.assertEqual(self.raw.frames,sit.packets(self.z))
        self.assertNotIn('WALK |',out)
    def test_heading_kept_before_first_toggle(self):
        def action(t,d,m):
            if once(self,t,8.5):tap(d)
            self.padgyro=lambda time:(0.,90. if 7.<=time<8. else 0.,0.)
            d.values[1]=96 if t>8.6 else 128
        out=self.runio(['--practice'],action,stop=9.3)
        self.assertIn('body LEFT |',out)
    def test_pad_check_is_independent(self):
        def action(t,d,m):
            self.padgyro=lambda time:(0.,90. if 3.5<=time<4.5 else 0.,0.)
            if once(self,t,3.4):tap(d)
        out=self.runio(['--pad-check'],action,stop=5.4)
        self.assertIn('L1 pressed.',out)
        self.assertIn('Controller yaw  +90.0',out)
        self.assertEqual(self.reads,0)
        self.assertFalse(self.hw or self.g.high or self.raw.frames or self.raw.writes)
    def test_switching_does_not_rezero(self):
        def action(t,d,m):
            if once(self,t,6.7) or once(self,t,8.5) or once(self,t,10.0):tap(d)
            self.padgyro=lambda time:(0.,90. if 7.<=time<8. else 0.,0.)
            d.values[1]=96 if t>10.1 else 128
        out=self.runio(['--practice'],action,stop=10.8)
        self.assertIn('body LEFT |',out)
        self.assertEqual(out.count('L1 | PAD'),2)
    def test_hid_stick_and_r1_when_evdev_stale(self):
        def raw(t,keys,axes):
            if t>8.:return {309},axes
            if 6.7<t<6.8:return {308},axes
            if t>6.9:return set(),[130,96,130,128]
            return set(),axes
        self.live_raw=raw
        out=self.runio(['--live'],stop=9.2)
        self.assertIn('L1 | PAD',out)
        self.assertIn('signal. R1',out)
        self.assertGreater(len(self.raw.frames),10)
        self.assertLess(max(self.stamps),8.04)
    def test_brief_stop_from_raw(self):
        def action(t,d,m):
            if once(self,t,6.7):tap(d)
            if t>6.9:d.values[1]=96
            if once(self,t,7.35):
                self.fr=len(self.raw.frames)
                self.faultpad='r1'
        out=self.runio(['--live'],action,stop=9.)
        self.assertIn('signal. R1',out)
        self.assertGreater(self.fr,3)
        self.assertEqual(len(self.raw.frames),self.fr)
    def test_pad_data_loss(self):
        for err in ('simple','crc','short','silent','same_clock'):
            with self.subTest(err=err):
                def action(t,d,m):
                    if once(self,t,6.7):tap(d)
                    if t>6.9:d.values[1]=96
                    if t>7.35:self.faultpad=err
                out=self.runio(['--live'],action,stop=9.,code=1)
                self.assertIn('WALK |',out)
                self.assertLess(max(self.stamps),7.57)
    def test_corrupt_factory(self):
        self.feature=feature()[:-1]+bytes([feature()[-1]^1])
        out=self.runio(['--live'],code=1)
        self.assertIn('Invalid DualSense Bluetooth calibration',out)
        self.assertFalse(self.g.high or self.raw.frames)
    def test_no_feature_simple_reports(self):
        self.feature_error=True
        self.basic=True
        out=self.runio(['--live'],stop=4.,code=1)
        self.assertIn('No full Bluetooth',out)
        self.assertFalse(self.g.high or self.raw.frames)
    def test_bad_bias(self):
        def action(t,d,m):
            self.padgyro=lambda t:(0.,30.,0.)
        out=self.runio(['--live'],action,stop=18.,code=1)
        self.assertIn('Keep the DualSense',out)
        self.assertFalse(self.g.high or self.raw.frames)
    def test_frozen_motion_with_live_pad(self):
        def action(t,d,m):
            if once(self,t,6.7):tap(d)
            if t>6.9:d.values[1]=96
            if t>7.3:self.faultpad='frozen'
        out=self.runio(['--live'],action,stop=10.)
        self.assertIn('DualSense motion data stopped changing',out)
        self.assertIn('all feet down',out)
        self.assertIn('signal. R1',out)
        self.assertLess(max(self.stamps),8.3)
