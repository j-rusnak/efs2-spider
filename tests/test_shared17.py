import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS
import test17
from test17 import m,c,guard,cal,points,pinout


def args(knee=None,ankle=None,slide=False):
    return NS(knee=knee,ankle=ankle,slide=slide,csv=None)


class Shared(unittest.TestCase):
    setUp=test17.Live.setUp
    tearDown=test17.Live.tearDown
    launch=test17.Live.launch

    def only(self,*joints):
        obj=m.read_json(m.TEACH)
        obj['points']={j:obj['points'][j] for j in joints}
        m.write_json(m.TEACH,obj,m.read_json(m.TEACH))

    def test_each_pair(self):
        z=m.centers(self.d)
        rows=points(self.d)
        for k in (j for j in rows if j[-1]=='k'):
            for a in (j for j in rows if j[-1]=='a'):
                pair={k:rows[k],a:rows[a]}
                maps=m.shared_points(args(),pair,z)
                self.assertEqual(len(maps.points),12)
                for j in m.moving(False):
                    src=k if j[-1]=='k' else a
                    self.assertEqual(maps.sources[j],src)
                    self.assertEqual(maps.points[j][1]-z[j],rows[src]['ticks']-z[src])
                    self.assertEqual(maps.points[j][0],rows[src]['angle_deg'])
                self.assertEqual(len(pair),2)

    def test_exact_shared_offsets_at_every_substep(self):
        self.only('RF.k','LR.a')
        plan=m.Plan('adaptive',guard.load(),self.d,m.mappings(args(),self.d))
        self.assertGreater(plan.last,90)
        z=m.centers(self.d)
        self.assertEqual(plan.frames[0],z)
        for ramp in plan.taps:
            for frame in ramp:
                for j in z:
                    if j[-1]=='h':
                        self.assertEqual(frame[j],z[j])
                    else:
                        src=plan.sources[j]
                        self.assertEqual(frame[j]-z[j],frame[src]-z[src])

    def test_half_tick_parity(self):
        self.only('RF.k','LR.a')
        plan=m.Plan('adaptive',guard.load(),self.d,m.mappings(args(),self.d))
        with patch.object(m,'angles',return_value=(m.rad(0.5),m.rad(-1.0))):
            frame=plan.frame(0.)[2]
        for j in plan.zero:
            self.assertEqual(frame[j]-plan.zero[j],dict(h=0,k=-2,a=2)[j[-1]])

    def test_existing_saved_pair(self):
        self.only('LM.k','RR.a')
        before=m.TEACH.read_bytes()
        out=self.launch([])
        self.assertIn('SHARED knee | LM.k | -3.0000',out)
        self.assertIn('SHARED ankle | RR.a | -2.5000',out)
        self.assertNotIn('LIVE BLOCKED',out)
        self.assertFalse(self.hw)
        self.launch(['--teach'])
        self.assertFalse(self.hw)
        self.launch(['--enter'])
        self.assertFalse(self.hw)
        self.launch(['--live'],'many')
        self.assertEqual(self.g.high,[24,11])
        self.assertEqual(self.raw.frames[:3],m.packets(m.centers(self.d)))
        saved=m.read_json(m.SIT)
        sources=saved['calibration']['reference_joint_by_target']
        self.assertEqual(set(sources.values()),{'LM.k','RR.a'})
        self.assertGreater(saved['foot_outward_model_mm'],0)
        self.assertEqual(m.TEACH.read_bytes(),before)
        for j,t in saved['sitting_ticks'].items():
            if j not in sources:
                self.assertEqual(t,m.centers(self.d)[j])
            else:
                src=sources[j]
                self.assertEqual(t-m.centers(self.d)[j],saved['sitting_ticks'][src]-m.centers(self.d)[src])

    def test_no_fallback_to_incorrect_joint(self):
        self.only('LR.k')
        out=self.launch(['--live'],expect=1)
        self.assertIn('one ankle',out)
        self.assertFalse(self.hw)
        out=self.launch(['--slide','--live'])
        self.assertIn('SHARED knee',out)
        self.assertNotIn('SHARED ankle',out)
        self.assertEqual(set(m.read_json(m.SIT)['calibration']['reference_joint_by_target'].values()),{'LR.k'})

    def test_resume_missing_type(self):
        self.only('LR.k')
        with patch.object(cal,'trim',return_value=m.centers(self.d)['RM.a']+40) as trim:
            self.launch(['--teach'],override=['separate','arm RM.a 270','-16deg','save 310'])
        self.assertEqual(trim.call_count,1)
        self.assertEqual(set(m.taught(self.d)['points']),{'LR.k','RM.a'})

    def test_teach_defaults_only_two(self):
        m.TEACH.unlink()
        with patch.object(cal,'trim',side_effect=[85,320]) as trim:
            self.launch(['--teach'],override=['separate','arm RM.k 265','60deg','save 85','arm RM.a 270','-20deg','save 320'])
        self.assertEqual(trim.call_count,2)
        self.assertEqual(set(m.taught(self.d)['points']),{'RM.k','RM.a'})

    def test_enter_existing_readings(self):
        m.TEACH.unlink()
        self.launch(['--enter'],override=['rm','85','60deg','save 85','LM.a','335','-20deg','save 335'])
        self.assertFalse(self.hw or self.raw.frames or self.g.high)
        self.assertEqual(set(m.taught(self.d)['points']),{'RM.k','LM.a'})
        out=self.launch(['--practice'])
        self.assertIn('SHARED knee | RM.k | -3.0000',out)
        self.assertIn('SHARED ankle | LM.a | -2.5000',out)
        self.assertFalse(self.hw or m.SIT.exists())

    def test_enter_mm_and_resume(self):
        self.only('RR.k')
        before=m.taught(self.d)['points']['RR.k']
        self.launch(['--enter'],override=['LF.a','365','42.4mm','save 365'])
        obj=m.taught(self.d)
        self.assertEqual(obj['points']['RR.k'],before)
        self.assertEqual(len(obj['points']),2)
        self.assertAlmostEqual(obj['points']['LF.a']['angle_deg'],-20,delta=.01)
        self.assertFalse(self.hw or self.raw.frames or self.g.high)

    def test_ambiguity_selection(self):
        self.only('RF.k','RR.k','LM.a')
        self.assertIn('--knee',self.launch(['--live'],expect=1))
        self.assertFalse(self.hw)
        self.assertIn('SHARED knee | RR.k',self.launch(['--live','--knee','RR.k']))
        self.assertEqual(set(m.read_json(m.SIT)['calibration']['reference_joint_by_target'].values()),{'RR.k','LM.a'})

    def test_full_legacy(self):
        obj=m.read_json(m.TEACH)
        obj['points']['LM.k']['ticks']+=13
        m.write_json(m.TEACH,obj,m.read_json(m.TEACH))
        out=self.launch([])
        self.assertNotIn('SHARED',out)
        points=m.mappings(args(),self.d)
        self.assertEqual(points.points['LM.k'][1],obj['points']['LM.k']['ticks'])
        self.assertEqual(points.sources,{j:j for j in points.points})
        self.assertIn('SHARED knee | LM.k',self.launch(['--knee','LM.k']))

    def test_out_of_pwm_rejected(self):
        rows=points(self.d)
        z=m.centers(self.d)
        z['LM.k']=180
        with self.assertRaisesRegex(ValueError,'LM.k cannot represent'):
            m.shared_points(args(),{'RF.k':rows['RF.k'],'RM.a':rows['RM.a']},z)
        z=m.centers(self.d)
        z['LR.a']=4050
        with self.assertRaisesRegex(ValueError,'LR.a cannot represent'):
            m.shared_points(args(),{'RF.k':rows['RF.k'],'RM.a':rows['RM.a']},z)

    def test_missing_explicit_source(self):
        self.only('RM.k','RR.a')
        self.assertIn('No saved ankle',self.launch(['--live','--ankle','RM.a'],expect=1))
        self.assertFalse(self.hw or self.g.high or self.raw.frames)

    def test_shared_readback_stop(self):
        self.only('LF.k','RR.a')
        self.launch(['--live'],'bad_read',expect=1)
        self.assertFalse(m.SIT.exists())

    def test_existing_profile_and_unchanged_safeguards(self):
        self.only('RF.k','LM.a')
        guard.PROFILE.unlink()
        self.assertIn('Step 15 clearance',self.launch(['--live'],expect=1))
        self.assertFalse(self.hw or self.g.high)

if __name__=='__main__':unittest.main(verbosity=2)
