import unittest
import os
import test17 as t
import test_bench17
import sit17 as m

event=t.f.event

def untouched(d,t,master):
    pass

def other(d,t,master):
    d.values[0]=0 if int(t*22)%2==0 else 255
    d.values[2]=255
    d.values[5]=0
    d.values[3]=240
    d.values[4]=180
    d.keys.update({304,305,307,310,311,314,315})
    d.events.append(event(305,int(t*4)%2))

class InputTest(unittest.TestCase):
    launch=t.Live.launch
    setUp=test_bench17.BenchTest.setUp
    tearDown=t.Live.tearDown
    cmd=['--extrapolate','--live']

    def test_all_non_controls_same_frames_with_presses_from_arming_to_save(self):
        ref=self.launch(self.cmd)
        baseline=list(self.raw.frames)
        self.assertEqual(ref.count('TARGET |'),3)
        self.inputs=other
        msg=self.launch(self.cmd)
        self.assertEqual(msg.count('TARGET |'),3)
        self.assertEqual(self.raw.frames,baseline)
        self.assertEqual(m.read_json(m.SIT)['drop_mm'],1)
        self.assertEqual(self.g.high,[24,11])

    def test_diagonal_only_inputs(self):
        def action(d,t,master):
            other(d,t,master)
            d.values[0]=214
            d.values[1]=215 if 2.2<t<2.7 or 3.4<t<3.9 else 128
        self.inputs=action
        msg=self.launch(self.cmd)
        self.assertEqual(msg.count('TARGET |'),2)
        self.assertEqual(m.read_json(m.SIT)['drop_mm'],2)
        self.assertIn('Step 17 v4',msg)

    def test_sideways_only_never_moves(self):
        def action(d,t,master):
            other(d,t,master)
            d.values[1]=129
        self.inputs=action
        msg=self.launch(self.cmd)
        self.assertEqual(msg.count('TARGET |'),0)
        self.assertEqual(self.raw.frames,m.packets(self.z))
        self.assertFalse(m.SIT.exists())

    def test_no_autorepeat_and_keep_polling(self):
        self.inputs=other
        msg=self.launch(self.cmd,fail='sustained')
        self.assertEqual(msg.count('TARGET |'),1)
        self.assertEqual(m.read_json(m.SIT)['drop_mm'],1)

    def test_neutral_vertical_after_startup(self):
        def action(d,t,master):
            other(d,t,master)
            d.values[1]=240 if .65<t<3.1 else 128
        self.inputs=action
        msg=self.launch(self.cmd)
        self.assertEqual(msg.count('TARGET |'),0)
        self.assertEqual(self.raw.frames,m.packets(self.z))

    def test_long_unarmed_wait_then_intentional_enable(self):
        def action(d,t,master):
            d.keys={308} if 72<t<79 else set()
            other(d,t,master)
            d.values[1]=250 if 74.<t<74.35 else 128
        self.inputs=action
        msg=self.launch(self.cmd)
        self.assertEqual(msg.count('TARGET |'),1)
        self.assertEqual(m.read_json(m.SIT)['drop_mm'],1)

    def test_preheld_never_arms(self):
        self.inputs=other
        msg=self.launch(self.cmd,'preheld',expect=1)
        self.assertIn('Circle or R1 stop',msg)
        self.assertFalse(self.g.high or self.raw.frames)

    def test_preheld_vertical_never_arms(self):
        def action(d,t,master):
            other(d,t,master)
            d.values[1]=250
            if t>4.0:d.keys.add(306)
        self.inputs=action
        msg=self.launch(self.cmd,expect=1)
        self.assertIn('Circle or R1 stop',msg)
        self.assertFalse(self.g.high or self.raw.frames)

    def test_brief_release_even_with_extra_inputs(self):
        self.inputs=other
        msg=self.launch(self.cmd,'brief_release')
        self.assertNotIn('SAVED',msg)
        self.assertFalse(m.SIT.exists())

    def test_cancel_and_faults(self):
        self.inputs=other
        for fail in ['silent','interrupt','delay','brief_circle','r1','circle','drop','overflow','q','watch','changed','settings','unused']:
            with self.subTest(fail=fail):
                self.launch(self.cmd,fail=fail,expect=1)
                self.assertFalse(m.SIT.exists())
                self.assertFalse(self.g.levels)

    def test_practice(self):
        self.inputs=other
        out=self.launch(['--practice','--extrapolate'])
        self.assertIn('Would offer save 1',out)
        self.assertFalse(self.hw or self.raw.frames or self.g.high or m.SIT.exists())

    def test_other_keyboard_text(self):
        sent=[]
        def action(d,t,master):
            if not sent and t>2.65:
                os.write(master,b'stray text\n')
                sent.append(True)
        self.inputs=action
        msg=self.launch(self.cmd)
        self.assertIn('SAVED',msg)
        self.assertTrue(sent)

if __name__=='__main__':
    unittest.main(verbosity=2)
