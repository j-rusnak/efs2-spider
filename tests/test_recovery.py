import test18 as t, unittest, random
from test18 import w,quiet
class Recovery(unittest.TestCase):
    setUp=t.fixture_case
    tearDown=t.t.Live.tearDown
    def runTest(self):
        r=random.Random(21)
        for g in w.GAITS:
            for i in range(24):
                old=w.command(*(r.uniform(-1.,1.) for j in range(3)))
                new=tuple(-k for k in old) if i%2 else w.command(*(r.uniform(-1.,1.) for j in range(3)))
                walker=w.Walker(w.Check(self.robot),g,True,quiet)
                walker.field=i%2==0
                walker.boost(r.randint(0,w.MAX_TAPS))
                midpoint=r.randint(1,len(walker.timing.groups)*12)
                for s in range(midpoint):
                    walker.step(old)
                walker.hold_heading()
                for j in range(120):
                    walker.step(w.ZERO)
                    if not walker.active: break
                self.assertFalse(walker.active)
                rest=walker.frame.counts
                for j in range(15): walker.step(w.ZERO)
                self.assertEqual(walker.frame.counts,rest)
                for s in range(850):
                    walker.step(new)
                    if walker.wait_neutral:break
                self.assertTrue(walker.wait_neutral)
                self.assertEqual(walker.frame.counts,self.robot.zero)
            print(g, '24 interruptions checked',flush=True)
if __name__=='__main__':unittest.main()
