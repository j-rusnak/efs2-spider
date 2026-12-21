import os, unittest
from unittest.mock import patch
import test18 as t
from test18 import w, sit, bench
from test19 import once,tap

class Fallback(unittest.TestCase):
    exact=True
    setUp=t.fixture_case
    tearDown=t.t.Live.tearDown
    runio=t.IO18.runio

    def test_turn_pad_then_clip_both_frames(self):
        for key in (True,False):
            for flag in ('--practice','--live'):
                with self.subTest(key=key,flag=flag):
                    def act(tm,d,m):
                        self.padgyro=lambda ts:(0.,90. if 6.8<ts<=7.8 else 0.,0.)
                        if key and once(self,tm,6.7):tap(d)
                        d.values[1]=96 if (7.95<tm<9.6 or 10.45<tm<11.35) else 128
                        if once(self,tm,8.06):tap(d)
                        if once(self,tm,8.2):self.fault='clipped'
                        if once(self,tm,10.1):tap(d)
                        if once(self,tm,10.2):os.write(m,b'zero\n')
                    out=self.runio([flag],act,stop=12.6)
                    self.assertEqual(out.count('IMU FAULT'),1)
                    pre,post=out.split('IMU FAULT')
                    self.assertIn('Robot IMU clipped gz=32767 (ranges +/-2 g, +/-250 deg/s)',post)
                    self.assertIn('BODY fallback',post)
                    self.assertEqual(pre.count('WALK | WAVE'),1)
                    self.assertEqual(post.count('WALK | WAVE'),1)
                    self.assertIn('all feet down',post)
                    self.assertIn('READY | BODY only',post)
                    self.assertLess(post.index('READY | BODY only'),post.index('WALK | WAVE'))
                    self.assertNotIn('L1 | PAD',post)
                    self.assertIn('Restart with working IMUs',post)
                    self.assertIn('Nothing to zero.',post)
                    self.assertIn('signal. R1',post)
                    self.assertLess(max(self.readlog),8.25)
                    if flag=='--practice':
                        if key:self.assertIn('body LEFT',pre)
                        self.assertIn('headings off | body FORWARD',post)
                        self.assertFalse(self.raw.frames or self.g.high)
                    else:
                        self.assertFalse(any(9.3<tm<10.44 for tm in self.stamps))
                        self.assertTrue(any(tm>10.45 for tm in self.stamps))

    def test_runtime_failures(self):
        for issue in ('error','timeout','empty','short','accelclip','frozen','config','dt','padfrozen','padclip','padgap'):
            with self.subTest(issue=issue):
                def act(tm,d,m):
                    if once(self,tm,6.7):tap(d)
                    d.values[1]=96 if (6.95<tm<8.8 or 9.3<tm<9.9) else 128
                    if once(self,tm,7.35):
                        self.fault=issue
                        if issue=='dt':self.clock.t+=.045
                        if issue=='padfrozen':self.faultpad='frozen'
                        if issue=='padclip':self.padaccel=lambda ts:(0.,32767./8192,0.)
                        if issue=='config':self.raw.data[0x68,0x1b]=8
                        if issue=='padgap':self.ts_offset=600000
                out=self.runio(['--live'],act,stop=11.1)
                self.assertEqual(out.count('IMU FAULT'),1)
                self.assertEqual(out.count('WALK | WAVE'),2)
                if issue=='accelclip': self.assertIn('ay=-32768',out)
                if issue=='padfrozen': self.assertIn('DualSense motion data stopped changing.',out)
                if issue=='padclip': self.assertIn('clipped DualSense motion sample.',out)
                if issue=='padgap':self.assertIn('DualSense motion gap',out)
                self.assertIn('signal. R1',out)
                self.assertLess(max(self.readlog),7.84)
                self.assertFalse(any(8.35<tm<9.29 for tm in self.stamps))
                self.assertTrue(any(tm>9.3 for tm in self.stamps))

    def test_short_neutral_held_stick_then_new_command(self):
        def act(tm,d,m):
            if once(self,tm,7.28):self.fault='clipped'
            d.values[1]=96 if 6.9<tm<8.62 or 8.69<tm<9.82 or 10.36<tm<10.97 else 128
            if once(self,tm,10.19):
                tap(d,306)
                tap(d,305)
        out=self.runio(['--live'],act,stop=12.5)
        self.assertEqual(out.count('WALK |'),2)
        self.assertEqual(out.count('READY | BODY only'),1)
        self.assertIn('WALK | RIPPLE',out)
        self.assertIn('X | requested top speed 105.00%',out)
        self.assertFalse(any(8.35<tm<10.35 for tm in self.stamps))
        self.assertTrue(any(tm>10.36 for tm in self.stamps))

    def test_once_wont_repeat(self):
        for timing in (7.07,7.43,8.47):
            with self.subTest(timing=timing):
                def act(tm,d,m):
                    if once(self,tm,6.7):tap(d)
                    d.values[1]=96 if (6.95<tm<9.73 or tm>10.5) else 128
                    if once(self,tm,timing):self.fault='clipped'
                out=self.runio(['--live','--once'],act,stop=21.)
                post=out.split('IMU FAULT')[1]
                self.assertIn('READY | BODY only',post)
                self.assertEqual(post.count('WALK | WAVE'),1)
                self.assertEqual(post.count('CYCLE | WAVE '),1)
                self.assertTrue(any(tm>10.67 for tm in self.stamps))
                self.assertLess(max(self.stamps),20.)

    def test_during_stand_then_ready(self):
        def act(tm,d,m):
            if self.first and tm>self.first+.18:self.fault='clipped'
            d.values[1]=96 if 7.1<tm<7.45 else 128
        out=self.runio(['--live'],act,stop=9.)
        self.assertTrue(out.index('STAND | 18')<out.index('IMU FAULT')<out.index('READY | BODY only')<out.index('WALK | WAVE'))
        self.assertEqual(out.count('READY | BODY'),1)
        self.assertIn('signal. R1',out)

    def test_body_only_without_sensors(self):
        for flag in ('--practice','--live'):
            with self.subTest(flag=flag):
                self.who=0x33
                def act(tm,d,m):
                    self.fault='error'
                    self.faultpad='frozen'
                    self.padaccel=lambda ts:(0.,32767./8192,0.)
                    if once(self,tm,3.):tap(d)
                    d.values[2]=200 if 3.34<tm<4.27 else 130
                with patch.object(w,'Heading',side_effect=AssertionError('Opened robot IMU')):
                    out=self.runio([flag,'--body-only'],act,stop=6.)
                self.assertIn('READY | BODY only',out)
                self.assertIn('Restart with working IMUs',out)
                self.assertIn('WALK | WAVE',out)
                self.assertEqual(self.reads,0)
                self.assertNotIn('IMU FAULT',out)
                self.assertIn('signal. R1',out)
                if flag=='--practice':
                    self.assertFalse(self.hw or self.raw.frames or self.g.high)
                else:self.assertTrue(self.raw.frames)

    def test_link_loss_and_r1_after_switch(self):
        for failure in ('same_clock','silent','short','crc','simple','disconnected','r1','q','mode','pwm'):
            with self.subTest(failure=failure):
                def act(tm,d,m):
                    if once(self,tm,7.1):self.fault='clipped'
                    if tm>7.65:d.values[1]=96
                    if once(self,tm,8.11):
                        if failure=='q':os.write(m,b'q\n')
                        elif failure=='disconnected':d.fail='disconnected'
                        elif failure=='mode':self.raw.data[64,0]=0
                        elif failure=='pwm':
                            read=self.raw.read_i2c_block_data
                            def corrupt_output(a,reg,n):
                                b=list(read(a,reg,n))
                                if a in (64,65) and n>=4:b[2]^=4
                                return b
                            self.raw.read_i2c_block_data=corrupt_output
                        else:self.faultpad=failure
                out=self.runio(['--live'],act,stop=10.,code=0 if failure in ('r1','q') else 1)
                self.assertIn('READY | BODY only',out)
                self.assertIn('WALK | WAVE',out)
                self.assertLess(max(self.stamps),8.48)
                if failure=='pwm':self.assertIn('PWM readback mismatch',out)
                if failure=='r1':self.assertIn('signal. R1',out)
                if failure=='q':self.assertIn('signal. Terminal stop',out)
                if failure in ('silent','same_clock'): self.assertIn('Bluetooth reports stopped',out)


    def test_imu_math_error_and_signal_separated(self):
        for abort in (False,True):
            with self.subTest(abort=abort):
                integrate=w.PadMotion.integrate
                def simulate(obj,raw,dt):
                    if self.clock.t>7.04:
                        if abort: raise w.power.pair.Stop('Stop signal received.')
                        raise ValueError('simulated orientation math')
                    return integrate(obj,raw,dt)
                def act(tm,d,m):
                    if tm>7.62:d.values[1]=96
                with patch.object(w.PadMotion,'integrate',simulate):
                    out=self.runio(['--live'],act,stop=9.25,code=130 if abort else 0)
                if abort:
                    self.assertNotIn('IMU FAULT',out)
                    self.assertNotIn('WALK |',out)
                else:
                    self.assertIn('DualSense orientation error. simulated orientation math',out)
                    self.assertIn('WALK |',out)
                    self.assertIn('signal. R1',out)

    def test_already_in_chassis_tilt_hold(self):
        update=w.Heading.update
        def tilted(h):
            yaw=update(h)
            return None if self.clock.t>7.0 else yaw
        def act(tm,d,m):
            if tm>7.36:self.fault='clipped'
            if tm>8.12:d.values[1]=96
        with patch.object(w.Heading,'update',tilted):
            out=self.runio(['--live'],act,stop=10.)
        self.assertIn('HOLD | robot too steep',out)
        self.assertIn('Chassis was too steep. Holding with power ON.',out)
        self.assertNotIn('READY | BODY only',out)
        self.assertNotIn('WALK |',out)
        self.assertIn('signal. R1',out)

    def test_sit_after_resuming(self):
        plan=bench.BenchTest.build(self)
        saved=dict(schema='spider.sitting17.1',drop_mm=21,path='adaptive',calibration=sit.snapshot(self.d,plan),
            standing_ticks=self.z,sitting_ticks=plan.frames[21])
        sit.write_json(sit.SIT,saved)
        def act(tm,d,m):
            if once(self,tm,6.73):tap(d)
            if once(self,tm,7.24):self.fault='error'
            d.values[1]=96 if 6.9<tm<8.4 or 9.25<tm<10.45 else 128
            if once(self,tm,12.):os.write(m,b'sit\n')
        out=self.runio(['--live'],act,stop=35.)
        self.assertEqual(out.count('WALK | WAVE'),2)
        self.assertIn('SIT | 21 mm',out)
        self.assertIn('Both boards FULL_OFF',out)
        self.assertEqual({(a,r):v for a,r,v in self.raw.frames},
                         {(a,r):v for a,r,v in sit.packets(plan.frames[21])})

if __name__=='__main__':unittest.main()
