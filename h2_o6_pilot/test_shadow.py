import unittest
from shadow import parse, offline, compare, Pair, Follower, np

class TestShadow(unittest.TestCase):
    def test_time(self):
        def row(t,k):return f'{t} {k}'+' 0'*14
        old=parse(row(1,4294967295),None)
        parse(row(1.01,0),old)
        for s in (row(.99,1),row(1.3,1),row(1.01,4294967295),row(1.01,4294967294),'bad',row(1.01,1)[:-1]+'nan'):
            with self.assertRaises(ValueError):parse(s,old)
    def test_comparison(self):
        _,g,h,_=next(offline())
        p=Pair()
        q,d,mm,deg=compare(p,Follower(p),g,h)
        self.assertGreater(abs(d[9]),90)
        h[2:]=q
        _,d,mm,deg=compare(p,Follower(p),g,h)
        np.testing.assert_allclose(np.r_[d,mm,deg],0,atol=1e-6)
        h[2]+=0.1
        _,d,mm,deg=compare(p,Follower(p),g,h)
        self.assertAlmostEqual(d[0],-np.degrees(.1))
        self.assertLess(mm[1],1e-6)
        self.assertGreater(mm[0],1)
        h[2]=10
        with self.assertRaises(ValueError):compare(p,Follower(p),g,h)

if __name__=='__main__':unittest.main()
