from itertools import combinations
from pathlib import Path
from random import Random
import ast, math, unittest
from unittest.mock import patch
import test17 as t
from test_shared17 import args
from sit17 import guard, cal
import sit17 as m

class BenchTest(unittest.TestCase):
    launch = t.Live.launch
    tearDown = t.Live.tearDown

    def setUp(self):
        t.Live.setUp(self)
        self.z=m.centers(self.d)
        prev=m.read_json(m.TEACH)
        refs={'RM.k':{'angle_deg':m.teaching_angle('RM.k','5mm'),'ticks':self.z['RM.k']-14},
              'RM.a':{'angle_deg':-12.0,'ticks':self.z['RM.a']+25}}
        m.write_json(m.TEACH,dict(prev,points=refs),prev)
        guard.PROFILE.unlink()
        self.travel=m.TEACH.read_bytes()
        self.maps=m.mappings(args(),self.d)

    def build(self, mode='adaptive', profile=None):
        maps=self.maps if mode!='radial-slide' else m.mappings(args(slide=True),self.d)
        return m.Plan(mode,profile or guard.load(),self.d,maps,extrapolate=True)

    def test_reproduce(self):
        before=self.launch(['--live'],expect=1)
        for s in ['-3.5153 ticks/deg','-2.0833 ticks/deg','First excluded step 6 mm','LIVE BLOCKED']:
            self.assertIn(s,before)
        self.assertFalse(self.hw or self.g.high or self.raw.frames)
        now=self.launch(['--extrapolate'])
        self.assertTrue('drop 123 mm' in now and 'drop  13 mm' in now)
        self.assertFalse('LIVE BLOCKED' in now or self.hw or self.g.high or self.raw.frames)

    def test_roundtrip(self):
        plan=self.build()
        self.assertEqual(plan.last,123)
        self.assertEqual(plan.frames[0],self.z)
        self.assertEqual(plan.frames[5]['RM.k'],self.z['RM.k']-14)
        self.assertEqual(plan.frames[6]['RM.k'],self.z['RM.k']-17)
        self.assertEqual(plan.frames[123]['RM.k'],self.z['RM.k']-71)
        self.assertEqual(plan.frames[123]['RM.a'],self.z['RM.a']-120)
        self.assertEqual(next(n for n in plan.frames if m.outward(n,plan.path)>.00001),13)
        self.assertTrue(any(v['RM.a']>self.z['RM.a'] for v in plan.frames.values()))
        self.assertTrue(any(v['RM.a']<self.z['RM.a'] for v in plan.frames.values()))
        for i,tap in enumerate(plan.taps):
            rev=plan.route(i+1,i)
            self.assertEqual((plan.frames[i+1],)+rev,tap[::-1])
            for a,b in zip(tap,tap[1:]):
                plan.bench.check(b)
                for j,v in b.items():
                    self.assertLessEqual(abs(v-a[j]),1)
                    if j[-1]=='h':
                        self.assertEqual(v,self.z[j])
                    else:
                        src='RM.'+j[-1]
                        self.assertEqual(v-self.z[j],b[src]-self.z[src])
                        actual_max=abs(v-self.z[j])*122/22.5*m.FULL_SWEEP[j[-1]]/2000
                        bound=70 if j[-1]=='k' else (30 if v>self.z[j] else 100)
                        self.assertLessEqual(actual_max,bound)
                    self.assertGreaterEqual(v*122/27.5,500)
                    self.assertLessEqual(v*122/22.5,2500)
        self.assertRaises(ValueError,plan.route,123,124)

    def test_continuity(self):
        plan=self.build()
        prev=m.X0
        for i in range(12301):
            d=i/100.
            k,a=m.angles(d,plan.path)
            x,z=m.fk2(k,a)
            self.assertAlmostEqual(z,d-m.H0)
            self.assertGreaterEqual(x-prev,-1.e-7)
            self.assertLessEqual(x-prev,.020001)
            prev=x

    def test_foreground_run(self):
        out=self.launch(['--live','--extrapolate'],fail='many')
        self.assertIn('Both relays commanded LOW',out)
        self.assertIn('CHECK | Expect A about 5.0 mm above K',out)
        self.assertEqual(self.g.high,[24,11])
        self.assertEqual(m.TEACH.read_bytes(),self.travel)
        self.assertFalse(guard.PROFILE.exists())
        saved=m.read_json(m.SIT)
        self.assertGreater(saved['drop_mm'],50)
        self.assertTrue(saved['calibration']['extrapolated'])
        self.assertFalse(saved['calibration']['profile']['verified_on_assembly'])
        self.assertIn('Extrapolated bench result',self.launch(['--show']))

    def test_fresh_enable_only(self):
        self.launch(['--extrapolate','--live'],fail='preheld',expect=1)
        self.assertFalse(self.hw and self.g.high)
        self.assertFalse(m.SIT.exists())

    def test_practice(self):
        self.assertIn('Would offer save 1',self.launch(['--practice','--extrapolate']))
        self.assertFalse(self.hw or self.g.high or m.SIT.exists())

    def test_foot_modes(self):
        p=self.build('radial-slide')
        self.assertGreater(p.last,5)
        self.assertTrue(all(row['LF.a']==self.z['LF.a'] for row in p.frames.values()))
        q=self.build('planted')
        self.assertTrue(5<q.last<123)
        self.assertTrue(all(m.outward(n,q.path)<1.e-7 for n in q.frames))

    def test_bad_hardware_and_missed_control(self):
        for fail in ('bus','bad_read','brief_circle','r1','drop','delay','watch','silent','unused','settings','q','drift'):
            with self.subTest(fail):
                self.launch(['--live','--extrapolate'],fail=fail,expect=1)
                self.assertFalse(m.SIT.exists())
                self.assertFalse(guard.PROFILE.exists())

    def test_incomplete_reference(self):
        obj=m.read_json(m.TEACH)
        del obj['points']['RM.a']
        m.write_json(m.TEACH,obj,m.read_json(m.TEACH))
        self.assertIn('one ankle',self.launch(['--extrapolate','--live'],expect=1))
        self.assertFalse(self.hw or self.g.high)

    def test_tight_clearance(self):
        m.write_json(guard.PROFILE,dict(t.profile(),radii_mm=[42.,42.,42.],verified_on_assembly=False))
        self.assertIn('clearance fails',self.launch(['--extrapolate','--live'],expect=1))
        self.assertFalse(self.hw or self.g.high)

    def test_bound_against_random_all_leg_positions(self):
        gap=m.fixed_hip_clearance(guard.load())
        self.assertGreater(gap,5)
        rand=Random(1726)
        for i in range(150):
            poses={l:tuple(map(m.rad,(rand.uniform(-10,10),rand.uniform(-35,70),rand.uniform(-30,100)))) for l in guard.LEGS}
            shapes={l:guard.footprint(guard.MOUNTS[l],p) for l,p in poses.items()}
            for a,b in combinations(guard.LEGS,2):
                for j in range(3):
                    for k in range(3):
                        dist=guard.segment_distance(shapes[a][j],shapes[a][j+1],shapes[b][k],shapes[b][k+1])
                        self.assertGreaterEqual(dist-70.-abs(m.G.dy)*((j==2)+(k==2)),gap-1.e-9)

    def test_fixed_hip(self):
        b=self.build().bench
        for j,tick in [('LM.h',self.z['LM.h']-1),('LR.a',self.z['LR.a']+41),('RM.k',self.z['RM.k']-72)]:
            d=dict(self.z);d[j]=tick
            self.assertRaises(ValueError,b.check,d)
        with patch.dict(guard.MOUNTS,{'RF':guard.MOUNTS['RF']._replace(alpha=math.pi)}):
            self.assertRaises(ValueError,m.fixed_hip_clearance,guard.load())

    def test_profile_and_pulse(self):
        p=self.build(profile=guard.profile([35.]*3,5.,[1.,4.,3.],True))
        self.assertLess(p.bench.bounds['RM.a'][1]-self.z['RM.a'],40)
        self.assertLess(self.z['RM.k']-p.bench.bounds['RM.k'][0],71)
        z=dict(self.z);z['LR.h']=112
        self.assertRaises(ValueError,m.Bench,'adaptive',guard.load(),z,self.maps.points,m.workspace.estimates())

    def test_saved_profile_preserved(self):
        m.write_json(guard.PROFILE,t.profile())
        old=guard.PROFILE.read_bytes()
        self.launch(['--extrapolate','--live'])
        self.assertEqual(old,guard.PROFILE.read_bytes())
        self.assertTrue(m.read_json(m.SIT)['calibration']['profile']['verified_on_assembly'])

if __name__=='__main__':
    unittest.main(verbosity=2)
