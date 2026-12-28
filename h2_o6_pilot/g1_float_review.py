"""Reproduce the user's 2026-12-27 FLOAT display offline. No DDS."""
from pathlib import Path
import numpy as np
import mujoco as mj

ROOT=Path(__file__).resolve().parent
XML=ROOT.parent/'g1-bimanual-sim/unitree_robots/g1/g1_29dof.xml'
Q=np.deg2rad([-8.9,31.2,-4.7,41.1,11.7,-90.9,42.6,
              -27.5,-10.2,-54.2,89.8,-44.3,-93.3,3.8])
CMD=np.array([-3.15,3.15,1.26,-1.99,-.34,-.51,.04,-4.17,-2.12,-.15,-1.42,.20,-1.01,-.13])
EST=np.array([-3.19,3,1.31,-2,-.38,-.52,.01,-3.94,-2.12,-.06,-1.25,.06,-.97,-.09])

def basis(extra):
    m=mj.MjModel.from_xml_path(str(XML))
    for side in ('left','right'):
        b=m.body(side+'_wrist_yaw_link')
        mass=b.mass[0]
        assert abs(mass-.254576)<1e-6
        b.ipos[:]=(mass*b.ipos+extra*np.array([.095,0,0]))/(mass+extra)
        b.mass[0]+=extra
    d=mj.MjData(m)
    mj.mj_setConst(m,d)
    d.qpos[m.jnt_qposadr[16:]]=Q
    cols=[]
    for axis in np.eye(3):
        m.opt.gravity[:]=-9.81*axis
        mj.mj_forward(m,d)
        cols.append(d.qfrc_bias[-14:].copy())
    return np.array(cols).T

if __name__=='__main__':
    old,new=basis(.55),basis(0)
    # Only fit shoulder/elbow commands. Wrist rows independently check the fit.
    ids=[0,1,2,3,7,8,9,10]
    up=np.linalg.lstsq(old[ids],CMD[ids],rcond=None)[0]
    print('estimated torso up',up,'norm',np.linalg.norm(up))
    up/=np.linalg.norm(up)
    before,after=old@up,new@up
    print('max old-vs-display Nm',max(abs(before-CMD)))
    print('joint,display_Nm,tau_est_Nm,old_model_Nm,base_model_Nm,extra_Nm')
    for j in range(14):
        print('%d,%.2f,%.2f,%.3f,%.3f,%.3f'%(j+15,CMD[j],EST[j],before[j],after[j],before[j]-after[j]))
    assert max(abs(before-CMD))<.03
