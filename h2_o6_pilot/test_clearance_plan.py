import unittest
from clearance_plan import Check,paired,clear,np,search,solve,sample

class PlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.c=Check(paired())

    def test_blocked_start(self):
        c=self.c
        row=c.measure(c.p.anchor)
        self.assertFalse(clear(row))
        np.testing.assert_allclose(row[:4],[-8.733,14.704,-12.936,21.42],atol=.05)
        with self.assertRaises(ValueError): c.measure(c.p.hi+.01)
        self.assertFalse(clear(np.full(10,np.nan)))

    def test_direct_alignment_rejected(self):
        c=self.c
        row=c.measure(solve(c.p,0,1,c.p.anchor))
        self.assertLess(row[3],0)
        self.assertFalse(clear(row))

    def test_sampled_segment(self):
        c=self.c
        mm,turn,rows=search(c)
        self.assertTrue(all(map(clear,rows)))
        self.assertGreaterEqual(rows[:,:4].min(),30)
        self.assertLessEqual(abs(np.degrees(np.diff(turn,axis=0))).max(),.25001)
        self.assertLess(max(rows[-1,5:7]),1)
        self.assertFalse(all(clear(c.measure(q)) for q in sample(c.p.anchor,turn[0],.25)))

if __name__=='__main__':unittest.main()
