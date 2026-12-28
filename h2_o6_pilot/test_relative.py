import unittest
from relative_replay import Relative,previous,load_baseline,logs,np
from shadow import parse
from body_check import columns,measure

class Check(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.h,cls.lower=load_baseline(logs/'body_pair_20261226_173755.csv')
        cls.q=previous()[1][0]
    def test_schema(self):
        for name in ('g1','h2'):
            self.assertEqual(len(columns(name)),32)
        self.assertEqual(columns('h2')[20],'h2_left_ankle_roll_joint')
        self.assertEqual(columns('g1')[20],'g1_left_ankle_pitch_joint')
        parse(' '.join(['0']*32),None,32)
        with self.assertRaises(ValueError):parse(' '.join(['0']*16),None,32)
    def test_reference(self):
        m=Relative(self.q,self.h,self.lower)
        u,dp,dr,gaps,c,_=m.frame(self.q)
        np.testing.assert_allclose(u,self.h,atol=1e-7)
        np.testing.assert_allclose([dp,dr],0,atol=1e-6)
        self.assertTrue(c and gaps[0]<0<gaps[1])
        before=measure(m,self.h,np.zeros(15))
        self.assertLess(before[0],gaps[0]-20)
    def test_dynamic(self):
        m=Relative(self.q,self.h,self.lower)
        g=self.q.copy();g[3]+=.05
        u,dp,dr,*_=m.frame(g)
        self.assertGreater(np.max(abs(u-self.h)),.01)
        np.testing.assert_array_equal(u[7:],self.h[7:])
        self.assertLess(dp[0],2)
        self.assertLess(dr[0],1)
if __name__=='__main__':unittest.main()
