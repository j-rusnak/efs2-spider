import ast, io, math, random, unittest, os
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
from contextlib import redirect_stdout
import test18 as t
from test18 import f, w, sit, bench, quiet, LEGS, GAITS, HOME, ZERO
import walk18 as v18

def tap(d,key=308):
    d.events.extend([f.event(key,1),f.event(key,0)])
def once(obj,tm,point):
    if tm>point and point not in obj.state:
        obj.state[point]=True
        return True
    return False

class MotionTest(unittest.TestCase):
    setUp=t.fixture_case
    tearDown=t.t.Live.tearDown
    def check_cycle(self,g,once,raw,yaw,taps):
        cmd=w.command(*raw)
        m=w.DriveMode(quiet)
        m.update(1,True)
        sim=w.Walker(w.Check(self.robot),g,once,quiet)
        sim.field=True
        sim.boost(taps)
        lift=0.;x=y=0.
        prev=sim.frame
        groups=0
        for i in range(1000):
            local=sim.pose[2] if sim.active else 0.
            p=m.resolve(cmd,yaw+lift+local,0.)
            frame=sim.step(p)
            if frame:
                if sim.tick==1:
                    target=sim.end.copy()
                    groups+=1
                self.assertEqual(target,sim.end)
                for leg in LEGS:
                    if leg not in sim.group:
                        self.assertLess(w.distance(w.anchor(sim.pose,sim.feet[leg]),sim.origin[leg]),1.e-6)
                for k in frame.q:
                    self.assertLessEqual(abs(w.deg(frame.q[k]-prev.q[k])),3.)
                prev=frame
                dx,dy,dh=w.rz(yaw+lift,sim.pose)
                # Straight at every instant, including simultaneous yaw and strafe.
                self.assertLess(abs((x+dx)*cmd[1]-(y+dy)*cmd[0]),1.e-6)
                if not sim.active:
                    x+=dx;y+=dy;lift+=dh
            if sim.cycles[g] >= (1 if once else 2):break
        n=1 if once else 2
        self.assertEqual(groups,n*len(sim.timing.groups))
        self.assertLess(w.distance((x,y,lift),tuple(n*v for v in cmd)),1.e-6)
        self.assertGreater(sim.check.min_margin,0.)
        self.assertGreater(sim.check.guard.minimum.reserve,0.)
        if once:
            self.assertEqual(sim.frame.counts,self.robot.zero)
            self.assertTrue(sim.wait_neutral)
            for i in range(45):sim.step(p)
            self.assertEqual(sim.cycles[g],1)
    def test_once_latches_straight_and_returns_home(self):
        for g in GAITS:
            for raw,h in [((0.,-1.,0.),90.),((0.,-1.,1.),-175.),((.86,-.62,-1.),80.),((1.,0.,-.22),-17.),((-.6,.74,.68),-90.)]:
                with self.subTest(gait=g,axes=raw):
                    self.check_cycle(g,True,raw,w.rad(h),2)
    def test_continuous_straight_and_turn_simultaneously(self):
        for g in GAITS:
            for raw,h in [((0.,-1.,0.),-90.),((0.,-1.,1.),176.),((.72,-.92,-1.),-179.),((.2,-.5,.6),90.),((0.,0.,-1.),22.)]:
                with self.subTest(gait=g,axes=raw):
                    self.check_cycle(g,False,raw,w.rad(h),w.MAX_TAPS)
    def test_body_unchanged(self):
        rng=random.Random(3)
        for g in GAITS:
            a=w.Walker(w.Check(self.robot),g,False,quiet)
            b=v18.Walker(v18.Check(self.robot),g,False,quiet)
            for i in range(400):
                if i%13==0:cmd=w.command(*(rng.uniform(-1,1) for j in range(3)))
                for sim in (a,b):
                    if i%101==0:sim.boost(1)
                    sim.step(cmd,int(i%75==0))
                self.assertEqual(a.feet,b.feet)
                self.assertEqual(a.frame.counts,b.frame.counts)
    def test_simulated_slip_with_measured_yaw(self):
        rng=random.Random(6500)
        for g in GAITS:
            m=w.DriveMode(quiet)
            m.update(1,True)
            sim=w.Walker(w.Check(self.robot),g,False,quiet)
            sim.boost(w.MAX_TAPS)
            sim.field=True
            yaw=0.
            for i in range(1250):
                yaw+=.013
                if i%41==0:
                    raw=w.command(*(rng.uniform(-1.,1.) for k in range(3)))
                if i%181==0:raw=ZERO
                cmd=m.resolve(raw,yaw,0.)
                self.assertAlmostEqual(w.distance(w.rz(yaw,cmd),raw),0.)
                sim.step(cmd,int(i%109==0))
                self.assertTrue(all(w.within(ZERO,l,sim.feet[l]) for l in LEGS))
            for _ in range(320):sim.step(home=True)
            self.assertEqual(sim.state,'PARKED')
            self.assertEqual(sim.frame.counts,self.robot.zero)
    def test_preview(self):
        with patch.object(w.c,'hardware',side_effect=AssertionError('hardware accessed')),redirect_stdout(io.StringIO()) as log:
            self.assertEqual(w.main([]),0)
        self.assertIn('Pad  +90',log.getvalue())
        self.assertIn('Pad  -90',log.getvalue())

class ControlTest(unittest.TestCase):
    exact=True
    setUp=t.fixture_case
    tearDown=t.t.Live.tearDown
    runio=t.IO18.runio
    def simulate(self,speed,mode=None):
        def action(tm,d,master):
            if once(self,tm,6.65):tap(d)
            self.gyro=lambda tm:speed if 7.0<=tm<8.0 else 0.
            d.values[1]=96 if 8.0<tm<9.5 else 128
        return self.runio(mode or ['--practice'],action,stop=10.75)
    def test_practice_signed_turns(self):
        for speed,label in [(0,'FORWARD'),(90,'RIGHT'),(-90,'LEFT'),(180,'BACK')]:
            with self.subTest(speed=speed):
                out=self.simulate(speed)
                self.assertIn('body '+label+' |',out)
                self.assertIn('WHO_AM_I 0x70',out)
                self.assertIn('0x68',out)
                self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)
                self.assertEqual(out.count('L1 | PAD'),1)
                self.assertIn('Stopped by operator or terminal signal. R1',out)
    def test_l1_tap_stays_enabled_held_once_keeps_alignment(self):
        def action(tm,d,master):
            if once(self,tm,6.67):
                d.keys.add(308);d.events.append(f.event(308,1))
            if 6.68<tm<7.6:d.events.append(f.event(308,2))
            if once(self,tm,7.61):
                d.keys.discard(308);d.events.append(f.event(308,0))
            if once(self,tm,8.55):tap(d)
            if once(self,tm,8.95):tap(d)
            self.gyro=lambda tm:-90. if 7.0<=tm<8.0 else 0.
            d.values[1]=96 if 9.25<tm<9.8 else 128
        out=self.runio(['--practice'],action,stop=11.)
        self.assertEqual(out.count('L1 | PAD'),2)
        self.assertEqual(out.count('L1 | BODY'),1)
        self.assertIn('body LEFT',out)
        self.assertIn('robot  -90.0',out)
        self.assertFalse(self.raw.frames or self.raw.writes)
    def test_preheld_ignored_until_new_press(self):
        def action(tm,d,master):
            if tm<7.1:d.keys.add(308)
            if once(self,tm,7.1):
                d.keys.discard(308); d.events.append(f.event(308,0))
            if once(self,tm,7.6):tap(d)
        out=self.runio(['--live'],action,stop=8.)
        self.assertEqual(out.count('L1 | PAD'),1)
        self.assertEqual(self.raw.frames,sit.packets(self.z))
        self.assertNotIn('WALK |',out)
    def test_queued_mode_change(self):
        def action(tm,d,master):
            d.values[1]=96 if 6.65<tm<7.25 else 128
            if once(self,tm,6.9):tap(d)
            if once(self,tm,7.9):tap(d)
        out=self.runio(['--practice'],action,stop=8.65)
        self.assertEqual(out.count('L1 | PAD'),1)
        self.assertEqual(out.count('L1 | BODY'),1)
        self.assertIn('L1 | Center the sticks.',out)
        self.assertLess(out.index('L1 | Center the sticks.'),out.index('L1 | PAD'))
        self.assertLess(out.index('L1 | PAD'),out.index('L1 | BODY'))
    def test_queued_on_once_waits_until_end(self):
        def action(tm,d,master):
            d.values[1]=0 if 6.9<tm<7.25 else 128
            if once(self,tm,6.7):tap(d)
            if once(self,tm,7.5):tap(d)
        out=self.runio(['--live','--once'],action,stop=12.)
        self.assertEqual(out.count('CYCLE | WAVE'),1)
        self.assertLess(out.index('CYCLE | WAVE'),out.index('L1 | BODY'))
        self.assertEqual({(a,r):v for a,r,v in self.raw.frames},{(a,r):v for a,r,v in sit.packets(self.z)})
    def test_live_reaches_right_target(self):
        out=self.simulate(90,['--live'])
        self.assertIn('L1 | PAD',out)
        self.assertNotIn('IMU FAULT',out)
        self.assertEqual(self.g.high,[24,11])
        self.assertGreater(self.first,5.25)
        self.assertGreater(len(self.raw.frames),65)
        first_run=list(self.raw.frames)
        def action(tm,d,master):
            d.values[0]=161 if 8.0<tm<9.5 else 130
        self.runio(['--live'],action,stop=10.75)
        # Similar body-right motion with a slightly different raw stick calibration.
        self.assertEqual(first_run[:3],sit.packets(self.z))
        self.assertEqual(first_run[3:6],self.raw.frames[3:6])
        self.assertLess(abs(len(first_run)-len(self.raw.frames)),10)
    def test_live_all_controls(self):
        def action(tm,d,master):
            if once(self,tm,6.8):tap(d)
            if once(self,tm,7.3):tap(d,305);tap(d,306)
            self.gyro=lambda tm:6. if 6.97<tm<10. else 0.
            d.values[1]=0 if 6.95<tm<10.0 else 128
            d.values[2]=0 if 7.<tm<10.2 else 130
            if once(self,tm,9.8):tap(d,306)
            if once(self,tm,11.2):tap(d);tap(d,309)
        out=self.runio(['--live'],action,stop=11.6)
        self.assertIn('L1 | PAD',out)
        self.assertIn('105.00%',out)
        self.assertIn('GAIT | RIPPLE',out)
        self.assertIn('GAIT | TRIPOD',out)
        self.assertIn('signal. R1',out)
        self.assertNotIn('L1 | BODY',out)
        self.assertNotIn('IMU FAULT',out)
    def test_prearm_r1_during_bias_check(self):
        def action(tm,d,master):
            if once(self,tm,1.9):tap(d,309)
        out=self.runio(['--live'],action,stop=9.)
        self.assertIn('signal. R1',out)
        self.assertFalse(self.raw.frames or self.g.high)
    def test_fault_before_enable(self):
        for fault in ('empty','short','spin','badmag','frozen','error','timeout','clipped','accelclip'):
            with self.subTest(fault=fault):
                def action(tm,d,master):
                    if tm>1.:self.fault=fault
                self.runio(['--live'],action,stop=15.,code=1)
                self.assertFalse(self.raw.frames or self.g.high)
    def test_steady_tilt_accepts_live(self):
        def action(tm,d,master):
            if tm>1.:self.fault='tilt'
        out=self.runio(['--live'],action,stop=7.5)
        self.assertIn('READY | BODY',out)
        self.assertIn('robot +3.1',out)
        self.assertEqual(self.raw.frames,sit.packets(self.z))
        self.assertIn('signal. R1',out)
    def test_retry_bias(self):
        def action(tm,d,master):
            if 3.<tm<3.15:self.fault='spin'
            else:self.fault=None
        out=self.runio(['--live'],action,stop=10.)
        self.assertIn('Trial 1/4 rejected',out)
        self.assertIn('READY | BODY',out)
        self.assertGreater(self.first,7.7)
    def test_bad_profile_before_power(self):
        self.profile_id=0x68
        out=self.runio(['--live'],code=1)
        self.assertIn('configuration differs from the profile',out)
        self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)
    def test_wrong_identity(self):
        self.who=0x71
        out=self.runio(['--live'],code=1)
        self.assertIn('WHO_AM_I',out)
        self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)
    def test_optional_wake_and_restore(self):
        self.power=0x40
        out=self.runio(['--practice'],code=1)
        self.assertIn('asleep',out)
        self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)
        self.simulate(-90,['--practice','--wake'])
        self.assertEqual(self.raw.writes,[(0x68,0x6b,0),(0x68,0x6b,0x40)])
        self.assertFalse(self.g.high or self.raw.frames)
    def test_alternate_imu_address(self):
        self.address=0x69
        out=self.simulate(90,['--practice','--address','0x69'])
        self.assertIn('address 0x69',out)
        self.assertIn('body RIGHT',out)
        self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)
    def test_fault_lands_without_resuming_a_held_command(self):
        for flag in ([],['--once']):
            for err in ['error','timeout','config','empty','frozen','short','clipped','dt']:
                with self.subTest(flag=flag,err=err):
                    def action(tm,d,master):
                        if once(self,tm,6.7):tap(d)
                        if tm>6.9:d.values[1]=96
                        if once(self,tm,7.35):
                            self.fault=err
                            if err=='config':self.raw.data[0x68,0x1b]=8
                            if err=='dt':self.clock.t+=.045
                        if once(self,tm,8.5):
                            self.fault=None
                            self.raw.data[0x68,0x1b]=0
                            tap(d);tap(d,305);tap(d,306)
                    out=self.runio(['--live']+flag,action,stop=10.)
                    self.assertIn('IMU FAULT',out)
                    self.assertIn('STAND | all feet down',out)
                    self.assertEqual(out.count('WALK |'),1)
                    self.assertNotIn('L1 | BODY',out)
                    self.assertNotIn('GAIT | RIPPLE',out)
                    self.assertNotIn('105.00%',out)
                    self.assertLess(max(self.stamps),8.38)
                    self.assertIn('signal. R1',out)
    def test_fault_allows_sit_from_hold(self):
        plan=bench.BenchTest.build(self)
        saved=dict(schema='spider.sitting17.1',drop_mm=17,path='adaptive',calibration=sit.snapshot(self.d,plan),
            standing_ticks=self.z,sitting_ticks=plan.frames[17])
        sit.write_json(sit.SIT,saved)
        def action(tm,d,master):
            if once(self,tm,6.7):tap(d)
            if 6.9<tm<7.8:d.values[1]=96
            else:d.values[1]=128
            if once(self,tm,7.4):self.fault='error'
            if once(self,tm,8.1):os.write(master,b'sit\n')
        out=self.runio(['--live'],action,stop=30.)
        self.assertIn('IMU FAULT',out)
        self.assertIn('SIT | 17 mm',out)
        self.assertIn('Both boards FULL_OFF',out)
    def test_controller_lost_field(self):
        def action(tm,d,master):
            if once(self,tm,6.7):tap(d)
            if tm>6.9:d.values[1]=96
            if tm>7.3:d.fail='disconnected'
        out=self.runio(['--live'],action,stop=9.,code=1)
        self.assertIn('L1 | PAD',out)
        self.assertLess(max(self.stamps),7.34)
        self.assertGreater(len(self.raw.frames),3)
        self.assertNotIn('IMU FAULT',out)
    def test_signal_during_sensor_update_is_immediate_cut(self):
        original=w.Heading.update
        def update(heading):
            if self.clock.t>7.35:
                self.at_stop=len(self.raw.frames)
                raise w.power.pair.Stop('Stop signal received.')
            return original(heading)
        def action(tm,d,master):
            if once(self,tm,6.7):tap(d)
            if tm>6.9:d.values[1]=96
        with patch.object(w.Heading,'update',update):
            out=self.runio(['--live'],action,stop=9.,code=130)
        self.assertIn('Stop signal received.',out)
        self.assertNotIn('IMU FAULT',out)
        self.assertGreater(self.at_stop,3)
        self.assertEqual(len(self.raw.frames),self.at_stop)
        self.assertLess(max(self.stamps),7.35)
    def test_zero_only_standing_in_either_mode(self):
        def action(tm,d,master):
            if once(self,tm,6.7):tap(d)
            self.gyro=lambda tm:90. if 7.0<=tm<8.0 else 0.
            if once(self,tm,8.3):os.write(master,b'zero\n')
            d.values[1]=96 if 8.75<tm<9.2 else 128
            if once(self,tm,9.):os.write(master,b'zero\n')
            if once(self,tm,9.43):os.write(master,b'zero\n')
            if once(self,tm,10.1):tap(d)
            if once(self,tm,10.4):os.write(master,b'zero\n')
        out=self.runio(['--practice'],action,stop=11.)
        self.assertEqual(out.count('ZERO |'),2)
        self.assertIn('body FORWARD',out)
        self.assertIn('robot  +90.0',out)
        self.assertEqual(out.count('Center sticks and wait for all feet down before zeroing.'),2)
        self.assertFalse(self.g.high or self.raw.frames or self.raw.writes)
