import os,sys,io,json,unittest,math,random,ast,fcntl,pty,select
from pathlib import Path
from contextlib import ExitStack,redirect_stdout,redirect_stderr,contextmanager
from types import SimpleNamespace as NS
from unittest.mock import patch
import test17 as t
import test_bench17 as bench
import walk20 as w
import rig19, hid20
from walk20 import sit,cal,c,power,guard,GAITS,LEGS,ZERO,HOME
from test17 import rel, f, bt, pad13

def quiet(*a):pass
def args():
    return NS(knee=None,ankle=None)
def fixture_case(self):
    bench.BenchTest.setUp(self)
    self.enterContext(patch.object(w,'HIP',self.root/'hip18.json'))
    self.hh=dict(schema='spider.hip18.1',joint='RM.h',pinout_sha256=sit.digest(self.d),
                 zero_ticks=self.z['RM.h'],lever_mm=w.G.L0,delta_ticks=12,angle_deg=-5.)
    sit.write_json(w.HIP,self.hh)
    self.robot=w.Robot(args(),True)

class Math18(unittest.TestCase):
    setUp=fixture_case
    tearDown=t.Live.tearDown
    def test_grammar(self):
        ast.parse(Path('walk20.py').read_text(),feature_version=(3,6))
    def test_hip(self):
        self.assertAlmostEqual(w.signed_measurement('-5mm'),-math.degrees(math.asin(5/w.G.L0)))
        self.assertEqual(w.signed_measurement('+4 deg'),4.)
        self.assertEqual(w.hip_scale(self.hh,self.d),-2.4)
        for x in [None,0.,float('inf'),float('nan'),True,35.]:
            self.assertRaises(ValueError,w.hip_scale,dict(self.hh,angle_deg=x),self.d)
    def test_control_signs(self):
        self.assertGreater(w.command(0,-1,0)[0],0)
        self.assertLess(w.command(0,1,0)[0],0)
        self.assertLess(w.command(1,0,0)[1],0)
        self.assertGreater(w.command(-1,0,0)[1],0)
        self.assertLess(w.command(0,0,1)[2],0)
        self.assertGreater(w.command(0,0,-1)[2],0)
        self.assertEqual(w.command(.04,-.031,.025),ZERO)
    def test_one_gaits(self):
        for gait in GAITS:
            for xyz in [(0,-1,0),(0,1,0),(1,0,0),(-1,0,0),(0,0,1),(0,0,-1),(.9,-1,-1)]:
                sim=w.Walker(w.Check(self.robot),gait,True,quiet)
                full=w.command(*xyz)
                visits=[]
                total=ZERO
                for tick in range(w.SLOT*len(sim.timing.groups)):
                    frame=sim.step(full if tick==0 else ZERO)
                    if frame:
                        if sim.tick==1:
                            visits.append(sim.group)
                        if sim.phase==1.:
                            total=w.advance(total,full,1./len(sim.timing.groups))
                        for l in LEGS:
                            if l not in sim.group:
                                self.assertLess(w.distance(w.anchor(sim.pose,sim.feet[l]),sim.origin[l]),1.e-6)
                self.assertEqual(visits,list(sim.timing.groups))
                self.assertEqual(sim.cycles[gait],1)
                self.assertEqual(sim.frame.counts,self.robot.zero)
                self.assertFalse(sim.air)
                self.assertLess(w.distance(total,w.advance(ZERO,full,1.)),1.e-6)
                self.assertGreater(sim.check.min_margin,55)
                self.assertGreater(sim.check.guard.minimum.reserve,5)
                self.assertEqual(len(set(s for g in visits for s in g)),6)
    def test_tap_does_not_repeat(self):
        sim=w.Walker(w.Check(self.robot),'tripod',True,quiet)
        for tick in range(261):
            sim.step(w.command(0,-1,0))
        self.assertEqual(sim.cycles['tripod'],1)
        sim.step()
        for tick in range(83):
            sim.step(w.command(0,1,0))
        self.assertEqual(sim.cycles['tripod'],2)
    def test_circle_during_swing(self):
        sim=w.Walker(w.Check(self.robot),'wave',False,quiet)
        sim.step(w.command(0,-1,0))
        for tick in range(100):
            self.assertEqual(sim.gait,'wave')
            sim.step(w.command(0,-1,0),int(tick==3))
            if not sim.active:break
        self.assertEqual(sim.gait,'ripple')
        self.assertFalse(sim.air)
        sim.step(ZERO,1)
        self.assertEqual(sim.gait,'tripod')
        sim.step(ZERO,1)
        self.assertEqual(sim.gait,'wave')
    def test_no_automatic_steps(self):
        sim=w.Walker(w.Check(self.robot),'wave',False,quiet)
        for tick in range(9):sim.step(w.command(0,-1,0))
        old=sim.pose
        for tick in range(90):sim.step(ZERO)
        self.assertEqual(old,sim.pose)
        self.assertFalse(sim.air)
        self.assertEqual(sim.state,'STAND')
        self.assertEqual(sim.completed,1)
        self.assertEqual(sim.recent,['RF'])
    def test_random_turn_and_gait(self):
        rng=random.Random(1234)
        for gait in GAITS:
            sim=w.Walker(w.Check(self.robot),gait,False,quiet)
            for i in range(1800):
                if i%32==0:
                    cmd=w.command(*(rng.uniform(-1,1) for _ in range(3)))
                sim.step(cmd,1 if rng.random()<.03 else 0)
            for i in range(360):sim.step(home=True)
            self.assertEqual(sim.state,'PARKED')
            self.assertEqual(sim.frame.counts,self.robot.zero)
            self.assertGreater(sim.check.guard.minimum.reserve,5.)
    def test_steer(self):
        for gait in GAITS:
            N=len(w.schedule(gait).groups)
            for xyz in [(0,-1,0),(0,1,0),(0,0,1),(0,0,-1),(-1,0,0),(1,0,0),(.8,.8,-1)]:
                cmd=w.command(*xyz)
                sim=w.Walker(w.Check(self.robot),gait,False,quiet)
                prev=None
                for t0 in range(w.SLOT*N*2):
                    if sim.cycles[gait]==2:break
                    frame=sim.step(cmd)
                    if not frame:continue
                    if sim.phase==1.:
                        self.assertLess(w.distance(sim.pose,w.advance(ZERO,cmd,1./N)),1.e-5)
                    self.assertEqual(len(frame.counts),18)
                    if prev:
                        for j in prev:
                            self.assertLessEqual(abs(frame.counts[j]-prev[j]),math.ceil(3*abs(self.robot.slope[j])))
                    prev=frame.counts
                self.assertEqual(sim.cycles[gait],2)
    def test_bad_center_invalidates_hip(self):
        self.d['joints']['LF.a']['zero_ticks']+=1
        self.assertRaises(ValueError,w.hip_scale,self.hh,self.d)
    def test_guard_rejects_crossing(self):
        checker=w.Check(self.robot)
        checker.frame(HOME,())
        for k in ['RM','RR']:
            q={(l,j):(w.rad(80.) if l==k and j=='h' else 0.) for l,j in sit.KEYS}
            self.assertRaises(ValueError,checker.evaluate,q,())
    def test_optional_sit(self):
        plan=bench.BenchTest.build(self)
        self.assertIsNone(w.lowering_route(self.robot))
        saved=dict(schema='spider.sitting17.1',drop_mm=30,path='adaptive',calibration=sit.snapshot(self.d,plan),
            standing_ticks=self.z,sitting_ticks=plan.frames[30])
        sit.write_json(sit.SIT,saved)
        frames,n,name=w.lowering_route(self.robot)
        self.assertEqual(frames[-1],plan.frames[30])
        self.assertEqual(n,30)
        saved['drop_mm']=70
        sit.SIT.write_text(json.dumps(saved))
        with redirect_stdout(io.StringIO()):
            self.assertIsNone(w.lowering_route(self.robot))

class IO18(unittest.TestCase):
    setUp=fixture_case
    tearDown=t.Live.tearDown

    def runio(self,mode,actions=None,stop=3.,error=None,code=0,noisy=False):
        self.hw=False
        self.g=g=rel.GPIO()
        self.raw=raw=t.Rig()
        self.device=d=f.Device()
        self.first=None
        clock=f.Clock()
        d.info=NS(bustype=5,vendor=1356,product=3302,version=276)
        d.name='DualSense Wireless Controller'
        d.uniq='AA:01'
        prof=dict(device=pad13.signature(d,f.ec),axes=d.axes,signs=d.signs,centers=d.centers,
                  buttons=d.buttons,schema='spider-pad-1',bt_unit='aa:01')
        bt.PROFILE.write_text(json.dumps(prof))
        ev=NS(ecodes=f.ec,InputDevice=lambda n:d,list_devices=lambda:['/dev/input/event9'])
        if error=='pre':raw.data[64,9]=0
        if error=='gpio':g.raise_on_high=11
        self.stamps=[]
        hip='--hip-check' in mode
        @contextmanager
        def hardware():
            self.hw=True
            bus=c.Bus(raw)
            orig=raw.write_i2c_block_data
            def write(a,r,values):
                self.assertTrue(bus.supply.ready)
                self.assertEqual(sum(g.levels.values()),1 if hip else 2)
                self.assertTrue(g.levels[power.RELAY[a]])
                self.assertIn((a,(r-6)//4),c.PINS.values())
                if not raw.frames:self.first=clock.t
                self.stamps.append(clock.t)
                orig(a,r,values)
                if error=='read':raw.data[a,r+2]^=1
                if error=='send' and len(raw.frames)==2:raise OSError('write error')
            with patch.object(raw,'write_i2c_block_data',write):
                yield bus
        dual=hid20.TestPad(self,clock,d)
        monitor=dual.monitor
        master,slave=pty.openpty()
        buf=io.StringIO()
        self.state={}
        rig19.setup(self,raw,clock)
        exact=getattr(self,'exact',False)
        def step(dt):
            clock.t+=dt
            tm=clock.t if (exact or hip) else max(0.,clock.t-4.5)
            if tm>stop+2:raise AssertionError('loop timeout')
            if noisy:
                d.values[5]=255 if round(tm*30)%2 else 0
                d.keys={304,307,310,311,314,315}
                d.values[3]=180
                d.values[4]=120

                d.events.append(f.event(304,int(tm*4)%2))
            if actions:actions(tm,d,master)
            if tm>2.4:
                if error=='gap':clock.t+=.28
                if error=='dropped':d.events.append(NS(type=0,code=3,value=0))
                if error=='device':d.fail='disconnected'
                if error=='mode':raw.data[64,0]=0
                if error=='brief':d.events.extend([f.event(309,1),f.event(309,0)])
                if error=='interrupt':raise KeyboardInterrupt
                if error=='q':os.write(master,b'q\n')
                if error=='target':raw.data[65,36]^=4
            if tm>stop:d.keys.add(309)
            if not (error=="silent" and tm>2.4):dual.send()
        def prompt(fd,msg):
            self.assertFalse(g.levels)
            return '-4.5mm' if msg.startswith('Measured') else ''
        clock.sleep=step
        with ExitStack() as st:
            st.callback(os.close,master)
            st.enter_context(patch.object(w,'PROFILE',self.level))
            st.enter_context(patch.object(w.imu,'time',clock))
            inp=st.enter_context(os.fdopen(slave,'r',encoding='utf8'))
            for item in [patch.object(cal,'open_reports',monitor),patch.object(cal.z,'time',clock),patch.object(cal,'time',clock),
                         patch.object(w,'time',clock),patch.dict(sys.modules,{'evdev':ev}),patch.object(fcntl,'ioctl',dual.ioctl),
                         patch.object(select,'poll',f.poller(d)),patch.object(c,'time',clock),patch.object(power,'time',clock),
                         patch.object(power.pair,'driver',return_value=g),patch.object(c,'hardware',hardware),
                         patch.object(sys,'stdin',inp),patch.object(cal,'prompt',side_effect=prompt),
                         redirect_stdout(buf),redirect_stderr(buf),patch.object(buf,'isatty',return_value=True)]:
                st.enter_context(item)
            rc=w.main(mode)
        self.assertEqual(rc,code,buf.getvalue()[-1800:])
        self.assertFalse(g.levels)
        self.assertTrue(all(raw.data[a,9+4*i]&16 for a in [64,65] for i in range(16)) or (not raw.frames))
        self.assertEqual(sit.TEACH.read_bytes(),self.travel)
        return buf.getvalue()

    def test_hip(self):
        w.HIP.unlink()
        def action(tm,d,master):
            d.values[0]=255 if 1.62<tm<4. else 130
            if tm>4.1 and not self.state:
                self.state[1]=1
                os.write(master,b'\n')
        out=self.runio(['--live','--hip-check'],action,stop=8.,noisy=True)
        self.assertEqual(self.g.high,[11])
        self.assertEqual(len(self.raw.frames),25)
        self.assertTrue(all((a,r)==(65,46) for a,r,vals in self.raw.frames))
        ticks=[v[2]+256*v[3] for a,r,v in self.raw.frames]
        self.assertEqual([t-self.z['RM.h'] for t in ticks],list(range(13))+list(range(11,-1,-1)))
        hip=w.hip_scale(sit.read_json(w.HIP),self.d)
        self.assertAlmostEqual(hip,12/w.signed_measurement('-4.5mm'))
    def test_hip_cancel(self):
        self.runio(['--live','--hip-check'],error='brief')
        self.assertEqual(sit.read_json(w.HIP),self.hh)
        self.assertEqual(self.g.high,[11])
    def test_stand_and_idle(self):
        out=self.runio(['--live'],stop=12.,noisy=True)
        self.assertEqual(self.g.high,[24,11])
        self.assertEqual(self.raw.frames,sit.packets(self.z))
        self.assertIn('R1',out)
        self.assertNotIn('WALK |',out)
        self.assertEqual(max(self.stamps),min(self.stamps))
    def test_no_automatic_stepping(self):
        def action(tm,d,master):
            d.values[1]=0 if tm<4.5 else 128
        out=self.runio(['--live'],action,stop=6.5)
        self.assertGreater(self.first,4.5)
        self.assertEqual(self.raw.frames,sit.packets(self.z))
    def test_cycle_all(self):
        def action(tm,d,master):
            d.values[1]=0 if 2.25<tm<8.35 or 9.<tm<12.25 or 13.<tm<15.15 else 128
            if 8.55<tm<8.8:
                if 1 not in self.state:
                    d.events.append(f.event(306,1));self.state[1]=True
                d.keys.add(306)
            if 12.6<tm<12.9 and 2 not in self.state:
                self.state[2]=True;d.events.extend([f.event(306,1),f.event(306,0)])
        out=self.runio(['--live','--once'],action,stop=15.8,noisy=True)
        self.assertIn('wave 1  ripple 1  tripod 1',out,out[-1500:])
        self.assertEqual(out.count('GAIT |'),2)
        self.assertEqual(self.g.high,[24,11])
        self.assertEqual(self.raw.frames[:3],sit.packets(self.z))
        latest={(a,r):v for a,r,v in self.raw.frames}
        self.assertEqual(latest,{(a,r):v for a,r,v in sit.packets(self.z)})
    def test_held_and_tapped(self):
        def action(tm,d,master):
            d.values[0]=250 if 2.2<tm<6. else 130
            if 2.5<tm<3.15:
                d.keys.add(306)
            if 3.85<tm<4.0 and not self.state:
                self.state[1]=1
                d.events.extend([f.event(306,1),f.event(306,0)])
        out=self.runio(['--live'],action,stop=7.6,noisy=True)
        self.assertEqual(out.count('GAIT |'),2)
        self.assertIn('queued RIPPLE',out)
        self.assertIn('TRIPOD',out)
        self.assertIn('Holding current stance',out)
        self.assertGreater(len(self.raw.frames),100)
    def test_practice_no_hw_no_hip(self):
        w.HIP.unlink()
        def action(tm,d,master):d.values[2]=0 if 2.3<tm<5. else 130
        out=self.runio(['--practice','--gait','tripod'],action,stop=6.)
        self.assertIn('CYCLE | TRIPOD 1',out)
        self.assertTrue(self.hw and self.reads)
        self.assertFalse(self.raw.frames or self.g.high or self.raw.writes)
    def test_missing_hip(self):
        w.HIP.unlink()
        before=self.runio(['--live'],code=1)
        self.assertIn('--hip-check',before)
        self.assertFalse(self.hw or self.g.high)
    def test_setup_errors(self):
        for err in ['gpio','pre']:
            with self.subTest(err=err):
                self.runio(['--live'],error=err,code=1)
                self.assertFalse(self.raw.frames)
    def test_fault_shutdown(self):
        for err in ['silent','gap','device','dropped','mode','send','read']:
            with self.subTest(err=err):
                self.runio(['--live'],error=err,code=1,noisy=True)
                self.assertTrue(self.raw.frames)
    def test_stop_shutdown(self):
        for err in ['interrupt','q','brief']:
            with self.subTest(err=err):
                out=self.runio(['--live'],error=err,noisy=True)
                self.assertTrue(self.raw.frames)
                self.assertIn('Stopped by operator',out)
                if err=='brief':self.assertIn('signal. R1',out)
    def test_sit(self):
        plan=bench.BenchTest.build(self)
        saved=dict(schema='spider.sitting17.1',drop_mm=60,path='adaptive',calibration=sit.snapshot(self.d,plan),
            standing_ticks=self.z,sitting_ticks=plan.frames[60])
        sit.write_json(sit.SIT,saved)
        def action(tm,d,master):
            d.values[1]=0 if 2.4<tm<4.5 else 128
            if tm>4.6 and not self.state:
                self.state[1]=True
                os.write(master,b'sit\n')
        log=self.runio(['--live'],action,stop=60.)
        self.assertIn('SIT | 60 mm',log,log[-1300:])
        self.assertNotIn('Stopped by operator',log)
        latest={(a,r):v for a,r,v in self.raw.frames}
        self.assertEqual(latest,{(a,r):v for a,r,v in sit.packets(plan.frames[60])})
        self.assertEqual(sit.read_json(sit.SIT),saved)

class More18(unittest.TestCase):
    setUp=fixture_case
    tearDown=t.Live.tearDown
    runio=IO18.runio
    def test_once_respects_selected_speed(self):
        sim=w.Walker(w.Check(self.robot),'wave',True,quiet)
        self.assertIsNone(sim.step(w.command(.12,0.,0.)))
        self.assertFalse(sim.active)
        sim.step(w.command(.25,0.,0.))
        self.assertTrue(sim.active)
        self.assertAlmostEqual(sim.batch[1],-w.SLOW_STRIDE)
    def test_once_gait_change_at_cycle_boundary(self):
        sim=w.Walker(w.Check(self.robot),'tripod',True,quiet)
        for n in range(90):
            self.assertEqual(sim.gait,'tripod')
            sim.step(w.command(0.,0.,.8),1 if n==6 else 0)
            if sim.cycles['tripod']:break
        self.assertEqual(sim.gait,'wave')
        self.assertEqual(sim.frame.counts,self.z)
    def test_all_noncontrols_identical_writes(self):
        def action(tm,d,master):
            d.values[1]=60 if 2.3<tm<4.0 else 128
            d.values[0]=220 if 3.1<tm<5.9 else 130
            d.values[2]=0 if 3.4<tm<5.4 else 130
        self.runio(['--live','--gait','ripple'],action,stop=7.)
        previous=list(self.raw.frames)
        self.runio(['--live','--gait','ripple'],action,stop=7.,noisy=True)
        self.assertEqual(self.raw.frames,previous)
    def test_r1_at_initialization(self):
        def action(tm,d,master):d.keys.add(309)
        self.runio(['--live'],action,stop=2.,code=1)
        self.assertFalse(self.g.high or self.raw.frames)
    def test_failed_servo_readback_in_motion(self):
        def action(tm,d,master):
            if tm>2.1:d.values[0]=240
            if tm>3.0:self.raw.data[65,0xfe]=0
        self.runio(['--live'],action,stop=6.,code=1)
        self.assertGreater(len(self.raw.frames),4)
    def test_move_stop_wont_sit(self):
        def action(tm,d,master):d.values[2]=0 if tm>2.2 else 130
        out=self.runio(['--live'],action,error='brief',stop=4.)
        self.assertIn('WALK |',out)
        self.assertIn('signal. R1',out)
        self.assertNotIn('SIT |',out)
    def test_positive_hip(self):
        self.hh['angle_deg']=5.35
        w.HIP.write_text(json.dumps(self.hh))
        robot=w.Robot(args(),True)
        self.assertGreater(robot.slope['LF.h'],0.)
        sim=w.Walker(w.Check(robot),'wave',False,quiet)
        sim.step(w.command(0.,-1.,0.))
        for i in range(60):
            sim.step(w.command(0.,-1.,0.))
            if sim.completed==1:break
        self.assertLess(sim.frame.counts['RM.h'],self.z['RM.h'])
    def test_while_idle_minute(self):
        self.runio(['--live'],stop=65.5,noisy=True)
        self.assertEqual(self.raw.frames,sit.packets(self.z))
    def test_hip_practice_and_save_cancel(self):
        def action(tm,d,master):
            d.values[0]=255 if 1.62<tm<4. else 130
            if tm>4.1 and not self.state:
                self.state[1]=1
                os.write(master,b'\n')
        out=self.runio(['--practice','--hip-check'],action,stop=8.,noisy=True)
        self.assertIn('Returning RM.h',out)
        self.assertFalse(self.hw or self.raw.frames or self.g.high)
        with patch.object(cal,'prompt',side_effect=['+2mm','q']),redirect_stdout(io.StringIO()):
            w.save_hip(None,self.d)
        self.assertEqual(w.sit.read_json(w.HIP),self.hh)
