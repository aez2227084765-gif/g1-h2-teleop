#include "g1_auto_candidate.hpp"
#include <cassert>
#include <iostream>
using namespace g1_hold;
int main(){
#ifdef G1_SIM_INTENT
    for(int sign:{-1,1})for(int scenario=0;scenario<5;scenario++){
        Candidate c;
        double q[7]{},dq[7]{},tau[7]{},g[7]{};
        JointOut out[7];
        c.init(q,tau);
        for(int i=-300;i<200;i++){
            bool active=i>=0 && (scenario!=0 || i%60<35);
            double ramp=active ? .005+(scenario==1 ? 0 : i*.00002) : 0;
            q[3]=sign*ramp;
            dq[3]=active && scenario!=1 ? sign*.01 : 0.;
            tau[3]=active ? sign*(scenario==2 ? .45 : scenario==3 ? 0 : -.45) : 0;
            c.step(q,dq,tau,g,.002,HoldMode::AUTO,1,1,1,out);
            assert(c.fault==Candidate::OK);
            assert(c.latched==(scenario!=4 || i<49));
        }
    }
    std::cout<<"10 elbow evidence tests passed\n";
#endif
    int count=0;
    for(int j=0;j<7;j++)for(int sign:{-1,1})for(int phase:{0,1})for(int cause:{1,2,3}){
        Candidate c;
        double q[7]{},dq[7]{},tau[7]{},g[7]{};
        JointOut out[7];
        auto tick=[&](){c.step(q,dq,tau,g,.002,HoldMode::AUTO,1,1,1,out);};
        c.init(q,tau);
        for(int i=0;i<400;i++)tick();
        assert(c.latched && !c.guarding);
        tau[j]=sign*(kBreakTauNm[j]+.1);tick();assert(!c.latched);
        tau[j]=0;
        for(int i=0;i<300;i++){dq[j]=sign*.043;q[j]+=dq[j]*.002;tick();assert(!c.latched);}
        dq[j]=0;
        for(int i=0;i<(phase?155:60);i++)tick();
        assert(c.guarding && c.latched==bool(phase) && c.fault==Candidate::OK);
        if(cause==1) {
            // continuous reverse drift instead of a position discontinuity
            dq[j]=-sign*.13;
            for(int i=0;i<100;i++){q[j]+=dq[j]*.002;tick();assert(c.fault==Candidate::OK);}
            q[j]+=dq[j]*.002;
        }
        if(cause==2)dq[j]=-sign*.46;
        if(cause==3)tau[j]=NAN;
        tick();
        assert(c.fault==cause && c.joint==j);
        tau[j]=dq[j]=q[j]=0;
        for(int i=0;i<500;i++){
            tick();assert(c.fault==cause && !c.latched);
            for(auto& o:out)assert(o.kp==0 && o.tau==0);
        }
        c.init(q,tau);tick();assert(c.latched && c.fault==Candidate::OK);
        count++;
    }
    std::cout<<count<<" injected channel faults passed, no auto-restart\n";
}
