import re,unittest,os
from unittest.mock import patch
import replay as r
from test18 import w,sit,bench
from test19 import once,tap
from test_tilt20 import up,to_pad

class Split(r.Bench):
    def runTest(self):
        self.assertEqual(w.MAX_IMU_DT,.040)
        self.assertEqual(w.DT,.025)
    def test_reported_timings(self):
        runs=[(40.5,'start',(.00079,.004,.005,.004)),(47.6,'walk',(.001,.005,.005,.006))]
        for target,stage,costs in runs:
            for version in [r.v3,w]:
                with self.subTest(target=target,version=version.__name__):
                    def act(tm,d,m):
                        self.padaccel=lambda t:to_pad(up(2.8,6.9))
                    out=self.exercise(version,restrict=stage,costs=costs,stop=16.,act=act)
                    if version is r.v3:
                        self.assertIn('IMU sample gap %.1f ms.'%target,out)
                        self.assertEqual('READY | BODY' in out,stage=='walk')
                    else:
                        self.assertNotIn('IMU FAULT',out)
                        self.assertIn('L1 | PAD',out)
                        self.assertIn('CYCLE | WAVE',out)
                        self.assertIn('signal. R1',out)
                        self.assertIn('TIMING |',out)
                        self.assertLess(max(self.deltas),40.)
                        print(target,[x for x in out.splitlines() if x.startswith('TRACKING')],flush=True)
    def test_true_gap_during_idle_and_movement(self):
        for where in ('idle','PWM writes','PWM readback','PWM end'):
            with self.subTest(place=where):
                orig=w.Heading.service
                late=[]
                def gap(h,stage):
                    if not late and stage==where and self.clock.t>7.4:
                        self.clock.t=h.last.t+.0476-.0003
                        late.append(self.clock.t)
                    return orig(h,stage)
                with patch.object(w.Heading,'service',gap):
                    out=self.exercise(w,restrict='idle' if where=='idle' else 'walk',costs=(.00075,.0041,.002,.002),stop=10.5)
                self.assertTrue(late)
                self.assertIn('IMU FAULT | IMU sample gap 47.6 ms.',out)
                self.assertIn('At '+where,out)
                self.assertIn('signal. R1',out)
                if where!='idle':
                    self.assertIn('STAND | all feet down',out)
                    self.assertEqual(out.count('WALK |'),1)
    def test_setup_signal_before_first_output(self):
        orig=w.Heading.service
        def late(h,where):
            if where=='PWM preparation' and not self.raw.frames:
                self.clock.t=h.last.t+.0476-.0003
            return orig(h,where)
        with patch.object(w.Heading,'service',late):
            out=self.exercise(w,restrict='start',code=1)
        self.assertFalse(self.raw.frames)
        self.assertIn('Stopped. IMU sample gap 47.6 ms.',out)
    def test_no_overlap_servo_commands_and_observations(self):
        log=[]
        send=w.c.Bus.send
        read=w.Heading.read
        def burst(b,a,reg,dat):
            log.append(('W',a,reg))
            return send(b,a,reg,dat)
        def sample(h,**kw):
            log.append(('I',))
            return read(h,**kw)
        with patch.object(w.c.Bus,'send',burst),patch.object(w.Heading,'read',sample):
            out=self.exercise(w,restrict='start',costs=(.001,.005,.005,.006))
        self.assertNotIn('IMU FAULT',out)
        i=log.index(('W',64,10))
        self.assertEqual(log[i:i+3],[('W',64,10),('W',65,10),('W',65,34)])
        self.assertGreater(len(log),500)
    def test_real_imu_io_failure_after_writes(self):
        orig=w.Heading.service
        for why in ('timeout','error','short','clipped'):
            with self.subTest(reason=why):
                def fault(h,where):
                    if where=='PWM writes' and self.clock.t>7.4:self.fault=why
                    return orig(h,where)
                with patch.object(w.Heading,'service',fault):
                    out=self.exercise(w,stop=11.)
                self.assertIn('IMU FAULT',out)
                self.assertEqual(out.count('WALK |'),1)
                self.assertIn('STAND | all feet down',out)
    def test_true_signal_in_extra_read(self):
        orig=w.Heading.read
        def signal(h,**kw):
            if h.phase=='PWM writes' and self.clock.t>7.4:
                self.before=len(self.raw.frames)
                raise w.power.pair.Stop('Stop signal received.')
            return orig(h,**kw)
        with patch.object(w.Heading,'read',signal):
            out=self.exercise(w,stop=11.,code=130)
        self.assertNotIn('IMU FAULT',out)
        self.assertEqual(len(self.raw.frames),self.before)
    def test_once_and_sit_on_busy_bus(self):
        plan=bench.BenchTest.build(self)
        saved=dict(schema='spider.sitting17.1',drop_mm=21,path='adaptive',calibration=sit.snapshot(self.d,plan),
            standing_ticks=self.z,sitting_ticks=plan.frames[21])
        sit.write_json(sit.SIT,saved)
        def act(tm,d,m):
            if tm>7.7:d.values[1]=128
            if once(self,tm,15.5):os.write(m,b'sit\n')
        out=self.exercise(w,act=act,options=['--once'],stop=30.,restrict='start',costs=(.00079,.004,.005,.004))
        self.assertNotIn('IMU FAULT',out)
        self.assertIn('CYCLE | WAVE 1',out)
        self.assertIn('SIT | 21 mm saved drop',out)
        self.assertIn('Both boards FULL_OFF',out)
