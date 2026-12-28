import unittest
from wrist_audit import Pair, baseline, assets, audit, load_baseline, set_body, ET, np, mj
from hand_view import visual, sync

class WristCheck(unittest.TestCase):
    def test_fk_and_render_copy(self):
        p=Pair()
        a,l=load_baseline(baseline)
        set_body(p,l)
        u=ET.parse(assets/'h2/H2.urdf')
        v=visual()
        for dq in np.vstack([np.zeros(14),np.eye(14),-np.eye(14)])*.05:
            errors=audit(p.h,a+dq,u)
            self.assertTrue(np.all(errors<[.001,.00001,.0001]))
            mj.mj_forward(p.h.m,p.h.d)
            original=p.h.d.qpos.copy()
            sync(v,p.h)
            np.testing.assert_array_equal(original,p.h.d.qpos)
            for w in p.h.w:
                vw=v.d.body(p.h.m.body(w).name)
                np.testing.assert_allclose(vw.xpos,p.h.d.xpos[w],atol=1e-9)
                np.testing.assert_allclose(vw.xmat,p.h.d.xmat[w],atol=1e-9)

if __name__=='__main__':unittest.main()
