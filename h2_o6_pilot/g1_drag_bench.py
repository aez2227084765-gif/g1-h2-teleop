"""Offline G1 AUTO bench. No DDS, robot services, or hardware commands."""
import ctypes as ct, subprocess, tempfile, sys, csv, importlib
from pathlib import Path
import mujoco as mj
import numpy as np

root=Path(__file__).resolve().parent
logs=root.parent/'03_轨迹和日志'
sys.path.insert(0,str(root.parent/'g1-bimanual-lab'))
model=importlib.import_module('17_hold_model')
replay='--replay' in sys.argv
intent='--intent' in sys.argv
damped='--damped' in sys.argv or intent
variant='--candidate' in sys.argv or damped
ramp='--ramp' in sys.argv
noise=None
if replay:
    raw=np.genfromtxt(root.parent/'g1-bimanual-lab/shadow_g_mj7284.csv',delimiter=',',names=True)
    ticks=raw['tick']-raw['tick'][0]
    assert np.all(np.diff(ticks)>0) and np.max(np.diff(ticks))<=2
    samples=np.column_stack([raw[f'{k}{j}'] for k in ('q','dq','tau_est') for j in range(15,29)])
    assert np.isfinite(samples).all()
    # Last available sample by device tick, no interpolation or looping.
    noise=(samples-samples.mean(axis=0))[np.searchsorted(ticks,np.arange(0,10000,2),side='right')-1]
    print('replay',len(raw),'ticks ->',len(noise),'steps; peak abs residual q,dq,tau',np.max(abs(noise.reshape(-1,3,14)),axis=(0,2)))
cpp=r''' 
#include "g1_auto_candidate.hpp"
#ifdef CANDIDATE
using Arm=g1_hold::Candidate;
#else
using Arm=g1_hold::ArmChannel;
#endif
extern "C" int run(bool reset,double* q,double* dq,double* measured,double* drive,double* actual,double* velocity) {
    static Arm a[2];
    shadow::Pose pose{};
    std::copy(q,q+14,pose.begin()+3);
    auto g=g1_hold::gravity_with_payload({1,0,0,0},pose);
    int bits=0;
    for(int s=0;s<2;s++){
        int i=7*s;
        if(reset)a[s].init(q+i,measured+i);
        g1_hold::JointOut out[7];
        a[s].step(q+i,dq+i,measured+i,g.data()+i,.002,g1_hold::HoldMode::AUTO,1,1,1,out);
#ifdef CANDIDATE
        if(a[s].fault)return -int(a[s].fault);
#endif
        if(a[s].latched)bits|=1<<s;
        for(int j=0;j<7;j++)drive[i+j]=out[j].tau+out[j].kp*(out[j].q-actual[i+j])-out[j].kd*velocity[i+j];
    }
    return bits;
}
'''
def bench(m,q0,step,side,duration,abrupt=False,shock=0,offset=0,idle=False,direction=1,bias=0.):
    d=mj.MjData(m)
    d.qpos[:]=q0
    mj.mj_forward(m,d)
    measured=d.qfrc_bias.copy()
    drive=np.zeros(14)
    j=7*side+3
    hist=[]
    finish=.9+duration
    release=finish if abrupt else finish+.28
    restart=release+1.2
    for i in range(len(noise) if idle else int((restart+3)/.002)):
        t=i*.002
        q,v,tau=d.qpos,d.qvel,measured
        if noise is not None:
            n=noise[i+offset]
            q,v,tau=q+n[:14],v+n[14:28],tau+n[28:]
        state=step(i==0,q,v,tau,drive,d.qpos,d.qvel)
        if idle:
            assert state==3,(i,state)
            d.qfrc_applied[:]=drive
            measured[:]=drive
            mj.mj_step(m,d)
            continue
        if state<0:
            if shock and 0<=t-release<=.15 and state in (-1,-2):
                print('shock',side,shock,'abrupt',abrupt,'fault',state,'ms',round((t-release)*1000),'deg',round(np.degrees(d.qpos[j]-q_at_release),3))
                return
            raise RuntimeError((state,t))
        target=q0[j]+direction*np.deg2rad(10)*np.clip((t-.9)/duration,0,1)
        # Virtual compliant guide on one elbow. Other arm has no external load.
        ext=0.
        if .9<=t<release:
            ext=35*(target-d.qpos[j])-2*d.qvel[j]
        if restart<=t<restart+1.28:
            target=q0[j]+direction*np.deg2rad(10)*max(0,1-(t-restart))
            ext=35*(target-d.qpos[j])-2*d.qvel[j]
        if shock and release<=t<release+.1:
            if i==round(release/.002):q_at_release=d.qpos[j]
            ext=shock
        hist.append((t,int(bool(state & (1<<side))),int(bool(state & (1<<(1-side)))),
                     np.rad2deg(d.qpos[j]-q0[j]),d.qvel[j],ext))
        d.qfrc_applied[:]=drive
        d.qfrc_applied[j]+=ext+bias
        measured[:]=drive
        mj.mj_step(m,d)
    if idle:
        print("static 10s both arms stayed locked")
        return
    assert not shock, "missed rebound"
    a=np.array(hist)
    assert np.isfinite(a).all() and np.all(a[:,2]==1)
    changes=np.where(np.diff(a[:,1]))[0]+1
    events=[('H' if a[i,1] else 'D')+f'{a[i,0]:.3f}' for i in changes]
    drift=max(abs(a[(a[:,0]>=release)&(a[:,0]<restart),3]-a[np.searchsorted(a[:,0],release),3]))
    held=a[np.searchsorted(a[:,0],restart)-1,3]
    print(side,duration,abrupt,events,'offset',offset,'guide_peak_Nm',round(max(abs(a[a[:,0]<release,5])),3), 'release_drift_deg',round(drift,3),'held_deg',round(held,3),'return_deg',round(a[-1,3],3))
    if variant:
        if intent and duration==4:
            assert .9<=a[changes[0],0]<1.8
        assert len(changes)==4 and a[changes[0],0]<finish and a[changes[1],0]<restart
        assert a[changes[2],0]>=restart and a[-1,1]==1 and abs(a[-1,3])<1 and drift<.6 and direction*held>8
    return a

def ramp_bench(m,q0,step,side,sign,rate_nm_s=0.,const_bias=0.,cap_nm=3.0,start_s=0.9,end_s=9.0):
    """No-drag external load test: constant +/-0.10 Nm bias control vs gradually ramping load."""
    d=mj.MjData(m)
    d.qpos[:]=q0
    mj.mj_forward(m,d)
    measured=d.qfrc_bias.copy()
    tau0=float(measured[7*side+3])
    drive=np.zeros(14)
    j=7*side+3
    steps=min(len(noise),int(end_s/.002)) if noise is not None else int(end_s/.002)
    max_deg=0.0
    max_ext=0.0
    max_dtau=0.0
    for i in range(steps):
        t=i*.002
        q,v,tau=d.qpos,d.qvel,measured
        if noise is not None:
            n=noise[i]
            q,v,tau=q+n[:14],v+n[14:28],tau+n[28:]
        state=step(i==0,q,v,tau,drive,d.qpos,d.qvel)
        if state<0:
            raise RuntimeError(('ramp_fault',side,sign,rate_nm_s,const_bias,state,t))
        assert bool(state & (1<<(1-side))), ('other_arm_unlocked',side,t)
        ext=0.0
        if t>=start_s:
            if const_bias!=0.0:
                ext=const_bias
            else:
                ext=sign*min(cap_nm,rate_nm_s*(t-start_s))
        deg=float(np.rad2deg(d.qpos[j]-q0[j]))
        dtau=float(measured[j]-tau0)
        if abs(deg)>abs(max_deg): max_deg=deg
        if abs(ext)>abs(max_ext): max_ext=ext
        if abs(dtau)>abs(max_dtau): max_dtau=dtau
        if not bool(state & (1<<side)):
            kind='const_bias' if const_bias!=0.0 else 'ramp'
            val=const_bias if const_bias!=0.0 else rate_nm_s
            print(f'load_test {kind} side={side} sign={sign:+d} rate_or_bias={val:.2f} '
                  f'unlocked=True t={t:.3f}s dt={t-start_s:.3f}s deg={deg:+.3f} '
                  f'ext_Nm={ext:+.3f} tau_est_Nm={float(measured[j]):+.3f} dtau_Nm={dtau:+.3f}')
            return (kind,side,sign,val,1,t,t-start_s,deg,ext,float(measured[j]),dtau)
        d.qfrc_applied[:]=drive
        d.qfrc_applied[j]+=ext
        measured[:]=drive
        mj.mj_step(m,d)
    kind='const_bias' if const_bias!=0.0 else 'ramp'
    val=const_bias if const_bias!=0.0 else rate_nm_s
    print(f'load_test {kind} side={side} sign={sign:+d} rate_or_bias={val:.2f} '
          f'unlocked=False max_deg={max_deg:+.3f} max_ext_Nm={max_ext:+.3f} max_dtau_Nm={max_dtau:+.3f}')
    return (kind,side,sign,val,0,-1.0,-1.0,max_deg,max_ext,tau0+max_dtau,max_dtau)

if __name__=='__main__':
    with (logs/'g1_start_execute_oAWtRb.csv').open() as f:row=next(csv.DictReader(f))
    q0=np.array([float(row[f'q_rad_{i}']) for i in range(15,29)])
    m,_=model.setup(np.r_[np.zeros(3),q0])
    m.opt.timestep=.002
    with tempfile.TemporaryDirectory() as tmp:
        lib=Path(tmp)/'bench.so'
        subprocess.run(['g++','-DG1_SIM_INTENT' if intent else '-DORIGINAL','-DDAMPED' if damped else '-DSTANDARD','-DCANDIDATE' if variant else '-DBASELINE','-std=c++17','-O2','-shared','-fPIC','-I',str(root),'-x','c++','-','-o',str(lib)],cwd=tmp,input=cpp,text=True,check=True)
        step=ct.CDLL(str(lib)).run
        step.argtypes=[ct.c_bool]+[np.ctypeslib.ndpointer(dtype=np.float64,shape=(14,),flags='C_CONTIGUOUS')]*6
        if replay:bench(m,q0,step,0,1,idle=True)
        tag='intent' if intent else 'damped' if damped else ('candidate' if variant else 'sim')
        with (logs/('g1_drag_'+tag+('_noise' if replay else '')+'.csv')).open('w') as f:
            f.write('side,duration,abrupt,t_s,hold,other_hold,elbow_delta_deg,elbow_rad_s,virtual_tau_Nm\n')
            for side in (0,1):
                for duration,abrupt in [(1,False),(4,False),(.55,True)]:
                    a=bench(m,q0,step,side,duration,abrupt)
                    np.savetxt(f,a,fmt=f'{side},{duration},{int(abrupt)},'+','.join(['%.6f']*6))
        if replay and variant:
            for offset in (1000,2000):
                for side in (0,1):bench(m,q0,step,side,.55,True,offset=offset)
        if variant:
            for side in (0,1):
                bench(m,q0,step,side,1,True,-8)
                for shock in (-5,5):bench(m,q0,step,side,1,False,shock)

        if intent and replay:
            for pose,angles in [('initial',q0),('alternate',model.POSE[3:].copy())]:
                for side in (0,1):
                    for sign in (-1,1):
                        for bias in (-.10,.10):
                            print('sweep',pose,sign,bias,end=' ')
                            bench(m,angles,step,side,4,direction=sign,bias=bias)

        if ramp:
            rows=[]
            # Control: constant +/-0.10 Nm bias with NO drag guide (must stay locked)
            for side in (0,1):
                for bias in (-0.10, 0.10):
                    r=ramp_bench(m,q0,step,side,1 if bias>0 else -1,const_bias=bias,end_s=6.0)
                    assert r[4]==0, ('const_bias_false_unlock',r)
                    rows.append(r)
            # Gradually increasing external load with NO drag guide
            for side in (0,1):
                for sign in (-1,1):
                    for rate in (0.10, 0.25, 0.50, 1.00, 2.00):
                        rows.append(ramp_bench(m,q0,step,side,sign,rate_nm_s=rate,cap_nm=3.0,end_s=9.0))
            with (logs/('g1_ramp_'+tag+('_noise' if replay else '')+'.csv')).open('w',newline='') as f:
                w=csv.writer(f)
                w.writerow(['kind','side','sign','rate_or_bias','unlocked','t_s','dt_s','elbow_deg','ext_Nm','tau_est_Nm','dtau_Nm'])
                w.writerows(rows)
