"""Offline Step 12 regression suite. No connections. Servo measurements in these
tests are invented specifically for testing interpolation, never for calibration.
"""
import csv
import io
from math import radians, degrees, isclose
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from contextlib import redirect_stdout
import struct
import sys
import select

from loop12 import (Controller,DEFAULT,CENTER,RELEASED,AlignedObserver,offset_acceleration,
                    I,ZERO,LEGS,add,mul,sub,mm,mv,tilt,angles,rpy,cone,body_fk,MOUNTS,transform,norm)
from servo12 import (keys,template,load,ticks,blocks,DedicatedPCA,prepare,FrameCheck,FIELDS)
from simulate11 import virtual_sample
from attitude11 import calibrate
from workspace import estimates
import jetson12 as hw
from step12 import demo,parse,Log


def table(bench=None):
    rows=[]
    for i,(l,j) in enumerate(keys(bench)):
        left,right=(190,451) if i%2 else (430,181)
        rows.append([l,j,hex(64+i//9),i%9,121,-42,left,317,60,right,100,1200])
    return rows


def load_rows(rows,bench=None):
    with TemporaryDirectory() as d:
        p=str(Path(d)/'act.csv')
        with open(p,'w',newline='') as f:
            csv.writer(f).writerows([FIELDS]+rows)
        return load(p,bench)


class FakeBus:
    def __init__(self):
        self.data={}
        self.writes=[]
        self.frames=[]
        self.fail=None
        self.closed=False
        for a in (64,65):
            self.data[a,0]=0x20
            self.data[a,1]=4
            self.data[a,0xfe]=121
            for ch in range(16):
                self.data[a,9+4*ch]=16
        self.data[0x68,0x75]=0x68

    def read_byte_data(self,a,r):
        return self.data.get((a,r),0)

    def read_i2c_block_data(self,a,r,n):
        assert (a,r,n)==(0x68,0x3b,14)
        return list(struct.pack('>7h',0,0,16384,0,21,20,0))

    def write_byte_data(self,a,r,v):
        self.writes.append((a,r,v))
        if r==0xfe:
            assert self.data[a,0]&16
        if r==0xfd:
            for ch in range(16):
                self.data[a,9+ch*4]=v
        self.data[a,r]=v

    def write_i2c_block_data(self,a,r,block):
        if a==self.fail:
            raise OSError('synthetic second board fault')
        assert self.data[a,0]&0x20 and len(block)<=32
        self.frames.append((a,r,block))
        for i,v in enumerate(block):
            self.data[a,r+i]=v

    def close(self):
        self.closed=True


class Sim(unittest.TestCase):
    def armed(self,**options):
        c=Controller(**options)
        self.assertIsNone(c.step(-.02,RELEASED))
        self.assertIsNotNone(c.step(0.,CENTER))
        return c

    def test_start_stop(self):
        c=Controller()
        self.assertIsNone(c.step(0.,CENTER))
        self.assertIsNone(c.step(.02,RELEASED))
        self.assertIsNone(c.step(.04,CENTER._replace(ly=.4)))
        self.assertIsNone(c.step(.06,CENTER))
        c.step(.08,RELEASED)
        f=c.step(.10,CENTER)
        self.assertLess(max(map(abs,f.q.values())),1.e-8)
        self.assertRaisesRegex(ValueError,'released',c.step,.12,RELEASED)
        self.assertRaisesRegex(ValueError,'Stopped',c.step,.14,CENTER)

    def test_trips(self):
        for dt,pad,R,err in [(.02,CENTER._replace(stop=True),I,'Circle'),(.06,CENTER,I,'Stale'),
                             (0,CENTER,I,'Stale'),(.02,CENTER,rpy(.2,0,0),'tilt'),
                             (.02,CENTER._replace(ly=float('nan')),I,'finite')]:
            self.assertRaisesRegex(ValueError,err,self.armed().step,dt,pad,R)
        self.assertRaisesRegex(ValueError,'margin',self.armed,s=DEFAULT._replace(margin=500))
        self.assertRaisesRegex(ValueError,'singular',self.armed,s=DEFAULT._replace(sigma=100))
        self.assertRaisesRegex(ValueError,'outside',Controller,limits={('LM','h'):(.1,.2)})

    def test_negative_roll_response(self):
        c=self.armed()
        f=c.step(.02,CENTER,rpy(.05,0,0))
        self.assertLess(f.correction[0],0.)
        self.assertLess(angles(f.pose.R)[0],0.)
        self.assertGreater(f.q['LM','k'],0.)
        self.assertLess(f.q['RM','k'],0.)
        self.assertEqual(len(f.stance),6)

    def test_tilt_cone_and_offset(self):
        angle=radians(4.)
        self.assertAlmostEqual(tilt(cone(rpy(.28,-.12,.47),angle)),angle)
        self.assertEqual(offset_acceleration((100.,0.,0.),(0.,0.,2.),(0.,0.,3.)),(-400.,300.,0.))
        samples=[virtual_sample(i*.02,I,ZERO) for i in range(101)]
        cal=calibrate(samples)
        self.assertEqual(AlignedObserver(cal).force_at_origin((0.,0.,1.),(0.,0.,2.),.02),(0.,0.,1.))
        obs=AlignedObserver(cal,(100.,0.,0.))
        f=obs.force_at_origin((-.4/9.80665,0.,1.),(0.,0.,2.),.02)
        self.assertAlmostEqual(f[0],0.)
        self.assertLess(f[1],0.)
        self.assertRaisesRegex(ValueError,'stale',obs.step,virtual_sample(2.2,I,ZERO))

    def test_world_mode(self):
        for frame in ('body','world'):
            c=self.armed(s=DEFAULT._replace(frame=frame))
            f=c.step(.02,CENTER._replace(ly=-1.),rpy(0.,0.,radians(90)))
            self.assertEqual(f.state,'WALK')
            if frame=='body':
                self.assertGreater(f.pose.p[0],0.)
            else:
                self.assertAlmostEqual(f.pose.p[0],0.)
                self.assertLess(f.pose.p[1],0.)
            self.assertTrue(set(f.stance)==set(LEGS)-{'RF','LM'})

    def test_closed_loop(self):
        records=[]
        c=Controller(cal=load_rows(table()),limits=estimates())
        out=io.StringIO()
        log=Log(out,c.check.order)
        demo(c,log,callback=records.append)
        self.assertEqual(log.n,801)
        self.assertEqual(log.states,['STAND','WALK','LAND','STAND'])
        self.assertEqual(c.lifts,4)
        self.assertTrue(2.<log.peak<2.4)
        self.assertLess(norm(records[250].measured[:2]),radians(.1))
        self.assertGreater(records[570].pose.p[2],2.)
        self.assertGreater(records[570].measured[0],radians(.5))
        self.assertLess(norm(records[-1].measured[:2]),radians(.01))
        self.assertGreater(log.min_margin,80.)
        self.assertGreater(log.min_sigma,40.)
        self.assertTrue(c.check.peak_accel<250.)
        prev=None
        for x in records:
            self.assertTrue(len(x.q)==len(x.pulses)==18)
            for l in LEGS:
                p=transform(x.pose,body_fk(MOUNTS[l],tuple(x.q[l,j] for j in 'hka')))
                self.assertLess(norm(sub(p,x.feet[l].p)),1.e-6)
                if l in x.stance and prev and l in prev.stance:
                    self.assertEqual(x.feet[l].p,prev.feet[l].p)
            prev=x
        rows=list(csv.reader(io.StringIO(out.getvalue())))
        self.assertEqual(len(rows),802)
        self.assertEqual({len(v) for v in rows},{68})

    def test_bench(self):
        c=Controller(bench='RM',cal=load_rows(table('RM'),'RM'))
        out=io.StringIO()
        log=Log(out,c.check.order)
        frames=[]
        demo(c,log,seconds=10.,callback=frames.append)
        self.assertEqual(set(log.last.q),{('RM','k'),('RM','a')})
        self.assertGreater(frames[125].q['RM','k'],0.)
        self.assertLess(max(map(abs,log.last.q.values())),1.e-6)
        self.assertEqual({len(row) for row in csv.reader(io.StringIO(out.getvalue()))},{36})
        self.assertEqual(log.last.pose,None)
        self.assertEqual(c.lifts,0)

    def test_unknown_pwm_and_gait_variants(self):
        for g in ('tripod','wave'):
            c=Controller(DEFAULT._replace(frame='world',gait=g))
            log=Log(None,c.check.order)
            demo(c,log,imu_mm=(100.,-10.,20.))
            self.assertEqual(log.last.pulses,{})
            self.assertEqual(log.last.stance,LEGS)
            self.assertGreater(log.min_margin,0.)


class Servo(unittest.TestCase):
    def test_template(self):
        with TemporaryDirectory() as d:
            p=str(Path(d)/'act.csv')
            template(p)
            self.assertRaises(FileExistsError,template,p)
            self.assertRaisesRegex(ValueError,'missing',load,p)

    def test_maps(self):
        for rows in (table()[:16],table()+table()[:1],[]):
            self.assertRaises(ValueError,load_rows,rows)
        for col,value in ((3,0),(3,16),(4,122),(5,0),(6,317),(7,0),(8,'inf'),(10,'nan'),(2,'0x68')):
            ar=table()
            ar[1][col]=value
            self.assertRaises(ValueError,load_rows,ar)

    def test_pwm_both_directions(self):
        m=load_rows(table())
        for key,s in m.items():
            self.assertEqual(ticks(s,s.lo),s.left)
            self.assertEqual(ticks(s,s.hi),s.right)
            self.assertEqual(ticks(s,0.),s.zero)
            self.assertEqual(ticks(s,s.lo*.5),round(.5*(s.zero+s.left)))
            self.assertRaises(ValueError,ticks,s,s.hi+.01)

    def test_limits(self):
        m=load_rows(table('RM'),'RM')
        key=('RM','a')
        for angle,why in [(2.,'limits'),(radians(4),'speed'),(radians(1),'acceleration')]:
            b=FrameCheck('RM',m)
            q=dict.fromkeys(m,0.)
            b.check(q,.02)
            q[key]=angle
            self.assertRaisesRegex(ValueError,why,b.check,q,.02)
            self.assertEqual(b.prev[key],0.)
        self.assertRaises(ValueError,FrameCheck('RM',m).check,{key:0.},.02)
        self.assertRaises(ValueError,FrameCheck('RM',m).check,q,.02)

    def test_packing_and_fault_shutdown(self):
        m=load_rows(table())
        counts={key:v.zero for key,v in m.items()}
        bus=FakeBus()
        p=DedicatedPCA(bus,m)
        p.open()
        bad=dict(counts)
        bad['RR','a']=4095
        self.assertRaises(ValueError,p.send,bad)
        self.assertFalse(bus.frames)
        p.send(counts)
        self.assertEqual(len(bus.frames),4)
        for s in m.values():
            self.assertEqual(bus.data[s.address,8+4*s.channel],s.zero&255)
            self.assertEqual(bus.data[s.address,9+4*s.channel],s.zero>>8)
        self.assertEqual(bus.data[64,9+15*4],16)
        bus.fail=65
        self.assertRaises(OSError,p.send,counts)
        p.close()
        self.assertTrue(all(bus.data[a,9+4*ch]==16 for ch in range(16) for a in (64,65)))
        self.assertRaises(ValueError,p.send,counts)

    def test_preflight_each_board(self):
        for reg,val in ((0xfe,123),(0,16),(1,0),(9,0)):
            bus=FakeBus()
            bus.data[65,reg]=val
            p=DedicatedPCA(bus,load_rows(table()))
            self.assertRaises(ValueError,p.open)
            self.assertFalse(bus.writes)
        prepare(bus,64,120)
        self.assertEqual(bus.data[64,0xfe],120)
        self.assertFalse(bus.frames)

    def test_disabled_defaults_and_deadlines(self):
        self.assertFalse(parse([]).write_pwm)
        for opts in ['--write-pwm','--monitor --bench RM --device test --write-pwm --supported',
                     '--write-pwm --monitor --supported --cal x --device x --bus 1 --estimates',
                     '--prepare 121 --board 0x40','--monitor --device test','--seconds nan']:
            self.assertRaises(ValueError,parse,opts.split())
        self.assertRaises(ValueError,hw.advance_deadline,4.,4.05)
        self.assertAlmostEqual(hw.advance_deadline(4.,4.003),4.02)
        self.assertRaises(ValueError,hw.check_sample_age,2.,2.03)


class Hardware(unittest.TestCase):
    # Linux adapters with a synthetic event device, deterministic clock and register model.
    def test_mocked_io(self):
        ec=SimpleNamespace(EV_ABS=3,EV_KEY=1,EV_SYN=0,ABS_X=0,ABS_Y=1,ABS_RX=3,ABS_RY=4,
                           BTN_TL=310,BTN_TR=311,BTN_EAST=305)
        class Device:
            name='fake USB'
            fd=7
            info=SimpleNamespace(bustype=3)
            def capabilities(self,absinfo=True):
                axes=[(i,SimpleNamespace(value=128,min=0,max=255)) for i in (0,1,3,4)]
                return {1:[305,310,311],3:axes}
            def active_keys(self):
                return [310] if clock[0]>=2.55 else []
            def close(self):
                self.closed=True
        class Poll:
            def register(self,*args):
                pass
            def poll(self,t):
                return []
        for write,fail in [(False,None),(True,None),(True,65)]:
            clock=[0.]
            def wait(dt):
                clock[0]+=dt
            dev=Device()
            fake=SimpleNamespace(ecodes=ec,InputDevice=lambda path:dev)
            bus=FakeBus()
            bus.fail=fail
            args=parse(['--monitor','--bus','1','--device','fake','--seconds','1.2'])
            args.write_pwm=write
            args.supported=write
            from center14 import PINS
            from test_relays14 import robot
            m=load_rows(table())
            for key,channel in m.items():
                board,port=PINS['.'.join(key)]
                m[key]=channel._replace(address=board,channel=port)
            # This mock alone supplies synthetic tracking and zero measurements.
            from leg_guard15 import profile
            ctrl=Controller(cal=m if write else None,clearance=profile([35]*3,5,[.1]*3,True))
            log=Log(None,ctrl.check.order)
            with robot(bus) as pins, patch.dict(sys.modules,{'evdev':fake}),patch.object(hw,'bus_open',lambda index:bus), \
                 patch.object(hw.select,'poll',Poll),patch.object(hw.time,'monotonic',lambda:clock[0]), \
                 patch.object(hw.time,'sleep',wait),redirect_stdout(io.StringIO()):
                if write:
                    import center14 as c
                    data=c.read_map()
                    for key,row in m.items():
                        data['joints']['.'.join(key)].update(zero_ticks=row.zero,prescale=row.prescale)
                    c.write_map(data)
                if fail:
                    self.assertRaises(OSError,hw.live,args,ctrl,log)
                else:
                    hw.live(args,ctrl,log)
                    self.assertGreater(log.n,10)
            self.assertTrue(bus.closed and dev.closed)
            if write:
                self.assertEqual(pins.high,[24,11])
                self.assertGreater(len(bus.frames),0)
                self.assertEqual(bus.writes[-2:],[(64,253,16),(65,253,16)])
            else:
                self.assertFalse(pins.high)
                self.assertFalse(bus.writes or bus.frames)


def run():
    suite=unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    result=unittest.TextTestRunner(verbosity=1).run(suite)
    if not result.wasSuccessful():
        raise SystemExit(1)


if __name__=='__main__':
    run()
