"""Offline tests. Synthetic tick widths and angles are not robot measurements."""
import csv
import io
import math
import sys
import unittest
from contextlib import redirect_stdout
from tempfile import TemporaryDirectory
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from calibration13 import (Obs,angles_from_grid,curve,export_records,make_samples,read_samples,
                           write_map,at_tick,from_links,SAMPLE)
from servo12 import load,ticks
from spider_math_hip import G, ankle2, fk2
from path13 import path,score,sheet,held,save
from bench13 import Jog,raw_channels,inspect_board,powered
from step13 import main
from test_loop12 import FakeBus
from loop12 import RELEASED,CENTER


def inputs():
    # Opposite directions, asymmetric slopes. Repeated anchors have small scatter.
    data=[]
    for j,n,s in [('k',295,-1),('a',317,1)]:
        for delta,role,value in [(-25,'anchor',-10),(-25,'anchor',-10.02),(-10,'check',-4.01),
                                 (0,'zero',.01),(12,'check',4.01),(30,'anchor',10),(0,'zero',-.02)]:
            data.append(Obs(j,n+delta*s,role,value))
    return data


def rows(samples=None,speed=10.):
    return export_records({j:curve(inputs() if samples is None else samples,j) for j in 'ka'},
                          'RM',64,[1,2],121,[speed,speed],[20,20],.2)


def channels(vel=10.):
    with TemporaryDirectory() as td:
        p=Path(td)/'act.csv'
        write_map(p,rows(speed=vel))
        return load(p,'RM')


class Geometry(unittest.TestCase):
    def test_grid(self):
        for k in range(-35,71,5):
            for a in range(-30,101,5):
                x,z=ankle2(math.radians(k))
                u,v=fk2(math.radians(k),math.radians(a))
                actual=angles_from_grid(x-G.L0,z+G.dz,u-G.L0,v+G.dz)
                for value,target in zip(actual,[k,a,G.L1,G.L2]):
                    self.assertAlmostEqual(value,target,places=7)
        self.assertRaises(ValueError,angles_from_grid,0,0,1,2)
        self.assertAlmostEqual(from_links(12.,7.)[1],-5.)

    def test_inference(self):
        c=curve([Obs('a',100,'anchor',-4),Obs('a',109,'anchor',5)],'a')
        self.assertEqual(c.center,104)
        self.assertIsNone(c.errzero)
        self.assertRaises(ValueError,curve,[Obs('k',1,'anchor',1),Obs('k',2,'anchor',2)],'k')

    def test_csv_grid(self):
        with TemporaryDirectory() as td:
            p=Path(td)/'obs.csv'
            make_samples(p)
            self.assertRaises(ValueError,read_samples,p)
            self.assertRaises(FileExistsError,make_samples,p)
            with open(p,'w',newline='') as f:
                csv.writer(f).writerows([SAMPLE,['k',200,'zero','',71.99,0,71.99,-123.96]])
            self.assertEqual(read_samples(p)[0].angle,0.)
            with open(p,'a',newline='') as f:
                csv.writer(f).writerow(['k',200,'zero','',790,3,70,-120])
            self.assertRaisesRegex(ValueError,'scale',read_samples,p)

    def test_rounding(self):
        m=channels()
        for s in m.values():
            for n in range(min(s.left,s.right),max(s.left,s.right)+1):
                self.assertEqual(ticks(s,at_tick(s,n)),n)
        self.assertLess(ticks(m['RM','k'],5),ticks(m['RM','k'],0))
        self.assertGreater(ticks(m['RM','a'],5),ticks(m['RM','a'],0))

    def test_data_rejections(self):
        for role in ('zero','check','anchor'):
            self.assertRaises(ValueError,rows,[x for x in inputs() if x.role!=role])
        q=inputs()
        q[2]=q[2]._replace(angle=-8)
        self.assertRaises(ValueError,rows,q)
        q=inputs()
        q[3]=q[3]._replace(angle=1.)
        self.assertRaises(ValueError,rows,q)
        q=inputs()
        q[0]=q[0]._replace(angle=-11)
        self.assertRaises(ValueError,rows,q)

    def test_step12(self):
        with TemporaryDirectory() as td:
            p=Path(td)/'obs.csv'
            out=Path(td)/'act.csv'
            with open(p,'x',newline='') as f:
                csv.writer(f).writerows([SAMPLE]+[list(r)+['']*4 for r in inputs()])
            with redirect_stdout(io.StringIO()):
                self.assertEqual(main(['fit',str(p),'--out',str(out),'--channels','1','2','--prescale','121',
                                       '--speed','10','10','--accel','20','20','--tol','0.2']),0)
            self.assertEqual(load(out,'RM'),channels())

    def test_path(self):
        m=channels()
        fs,c=path('RM',m)
        self.assertEqual((len(fs),fs[-1].time),(1151,23.))
        home,up,h2,out,h3=held(fs)
        self.assertAlmostEqual(up.k,3.982535,places=6)
        self.assertAlmostEqual(up.a,-3.902186,places=6)
        self.assertAlmostEqual(out.k,-.080291,places=6)
        self.assertAlmostEqual(out.a,2.392010,places=6)
        self.assertEqual(home.counts,h2.counts)
        self.assertEqual(home.counts,h3.counts)
        for f in fs:
            self.assertTrue(abs(f.x-G.L1)<1.e-7 or abs(f.z+G.L2)<1.e-7)
            self.assertEqual(set(f.counts),set(m))
        self.assertRaisesRegex(ValueError,'speed',path,'RM',channels(.5))
        self.assertRaises(ValueError,path,'RM',m,55.,10.)
        self.assertRaises(ValueError,path,'RM',m,5.,5.,.02)
        self.assertRaises(ValueError,path,'RM',None,1000.,5.)
        self.assertRaises(ValueError,path,'RM',None,float('nan'))

    def test_scoring(self):
        frames,c=path('RM')
        with TemporaryDirectory() as td:
            p=Path(td)/'obs.csv'
            save(frames,c,Path(td)/'trajectory.csv')
            sheet(frames,p)
            self.assertRaises(ValueError,score,p)
            with open(p) as f:
                h,*data=csv.reader(f)
            for i,r in enumerate(data):
                r[3:]=[float(r[1])+(3 if i==4 else 0),float(r[2])+(4 if i==4 else 0)]
            with open(p,'w',newline='') as f:
                csv.writer(f).writerows([h]+data)
            with redirect_stdout(io.StringIO()):
                rms,peak,shift=score(p)
            self.assertAlmostEqual(rms,math.sqrt(5))
            self.assertEqual((peak,shift),(5.,5.))


class Fixture(unittest.TestCase):
    def test_read(self):
        b=FakeBus()
        b.data[64,12]=20
        b.data[64,13]=1
        b.data[64,10]=5
        with redirect_stdout(io.StringIO()):
            self.assertEqual(inspect_board(b,64,[1,2]),(121,[271,None]))
        self.assertFalse(b.writes or b.frames)

    def test_jog(self):
        _,starts=raw_channels('a','RM',64,[1,2],121,[315,310],[309,311])
        jog=Jog(starts,('RM','a'),309,311)
        self.assertTrue(jog.step(.9,0.))
        self.assertFalse(jog.step(.9,1.))
        jog.step(0.,2.)
        with redirect_stdout(io.StringIO()):
            self.assertFalse(jog.step(.9,2.1))
        self.assertEqual(jog.counts,{('RM','k'):315,('RM','a'):311})
        jog.step(0.,2.2)
        self.assertTrue(jog.step(-1.,2.4))
        self.assertRaises(ValueError,raw_channels,'a','RM',64,[2,2],121,[315,310],[309,311])

    def fake(self,script,with_path,fail=False):
        b=FakeBus()
        if fail:
            b.fail=64
        dev=SimpleNamespace(info=SimpleNamespace(bustype=3),close=lambda:None)
        ev=SimpleNamespace(ecodes=None,InputDevice=lambda p:dev)
        a=SimpleNamespace(write_pwm=True,supported=True,device='fake',bus=1,leg='RM',address=64,
                          right_axes=('x','y'),joint='a',window=[309,311])
        clock=[0.]
        from test_relays14 import robot
        # Simulate a neutral wait and keep L1 held during staggered relay startup.
        def read():
            if clock[0]<.4:
                return RELEASED
            if not (pins.high==[24,11] and clock[0]+1.e-9>=.60):
                return CENTER
            return next(script)
        reader=SimpleNamespace(get=read)
        def wait(t):
            clock[0]=t
        frames=None
        if with_path:
            m=channels()
            m={key:channel._replace(address=64 if key[1]=='k' else 65,channel=4) for key,channel in m.items()}
            frames,_=path('RM',m)
            start=None
        else:
            m,start=raw_channels('a','RM',64,[4,4],121,[315,310],[309,311],65)
        with robot(b) as pins,patch.dict(sys.modules,{'evdev':ev}),patch('bench13.bus_open',return_value=b), \
             patch('bench13.USBPad',return_value=reader),patch('bench13.wait_for',wait), \
             patch('bench13.time.monotonic',lambda:clock[0]),redirect_stdout(io.StringIO()):
            if fail:
                self.assertRaises(OSError,powered,a,m,frames,start)
            else:
                powered(a,m,frames,start)
        self.assertTrue(b.closed)
        self.assertEqual(pins.high,[24,11])
        self.assertEqual(b.writes[-2:],[(64,253,16),(65,253,16)])
        return b

    def test_live_jog(self):
        right=CENTER._replace(lx=1)
        b=self.fake(iter([CENTER,right,right,RELEASED]),False)
        self.assertEqual(len(b.frames),4)

    def test_live_path(self):
        b=self.fake(iter([CENTER]*1151),True)
        self.assertEqual(len(b.frames),2302)
        self.assertEqual(b.frames[:2],b.frames[-2:])

    def test_stop(self):
        b=self.fake(iter([CENTER,CENTER,RELEASED]),True)
        self.assertEqual(len(b.frames),4)
        self.fake(iter([CENTER]),True,True)


def run():
    suite=unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    if not unittest.TextTestRunner(verbosity=1).run(suite).wasSuccessful():
        raise SystemExit(1)


if __name__=='__main__':
    run()
