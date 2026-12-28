#pragma once
// Shared G1 AUTO candidate wrapper.
// Offline simulation: fault zeroes output and terminates simulation.
// Live v3.4 controller: fault transitions to safe damped stop (kp=0, kd=2.0, tau=0), latches exit, and restores ai_sport.
#include "g1_gravity_core.hpp"
namespace g1_hold {
struct Candidate : ArmChannel {
    enum Fault { OK, Excursion, Speed, Invalid };
    static const char* fault_name(Fault f) {
        switch (f) {
            case OK: return "OK";
            case Excursion: return "EXCURSION";
            case Speed: return "SPEED";
            case Invalid: return "INVALID";
        }
        return "UNKNOWN";
    }
    Fault fault=OK;
    int joint=-1;
    bool guarding=false;
    double stopped=0;
#ifdef DAMPED
    bool enable_damped=true;
#else
    bool enable_damped=false;
#endif
#ifdef G1_SIM_INTENT
    bool enable_intent=true;
#else
    bool enable_intent=false;
#endif
    double push_time=0, push_start=0;
    std::array<double,7> reference{};
    static constexpr double quiet=.021, learn=.006;
    void init(const double* q,const double* t) {
        const bool keep_damped=enable_damped, keep_intent=enable_intent;
        *this=Candidate{};
        enable_damped=keep_damped;
        enable_intent=keep_intent;
        ArmChannel::init(q,t);
    }
    void force_latch(const double* q,const double* t=nullptr) {
        guarding=false; stopped=0; push_time=0;
        ArmChannel::force_latch(q,t);
    }
    void force_release() {
        guarding=false; stopped=0; push_time=0;
        ArmChannel::force_release();
    }
    void trip(Fault f,int j) {
        fault=f; joint=j; latched=false;
        tau_bias.fill(0); blend=0;
    }
    void step(const double* q,const double* dq,const double* tau,const double* g,
              double dt,HoldMode mode,double scale,double breakout,double w,JointOut* out) {
        std::fill(out,out+7,JointOut{});
        if(fault!=OK)return;
        if(!(dt>0 && dt<=.01))return trip(Invalid,-1);
        double vmax=0;
        for(int j=0;j<7;j++){
            if(!std::isfinite(q[j])||!std::isfinite(dq[j])||
               !std::isfinite(tau[j])||!std::isfinite(g[j]))return trip(Invalid,j);
            vmax=std::max(vmax,std::abs(.85*dq_filt[j]+.15*dq[j]));
        }
        if(mode!=HoldMode::AUTO){
            // Explicit FLOAT / LOCK modes bypass AUTO rebound/intent guards while retaining NaN protection.
            guarding=false; stopped=0; push_time=0;
            ArmChannel::step(q,dq,tau,g,dt,mode,scale,breakout,w,out);
            return;
        }
        // A pause suggests release. No force sensor, so this is only a proxy.
        // A large reversal can occur before any quiet window is observed.
        if(!latched){
            for(int j=0;j<7;j++){
                if(std::abs(dq[j])>=.45 && dq[j]*dq_filt[j]<0 && std::abs(dq_filt[j])>=quiet)
                    return trip(Speed,j);
            }
            if(vmax>=quiet) quiet_s=0;
            stopped=vmax<quiet ? stopped+dt : 0;
            if(!guarding && stopped>=.040){
                guarding=true; std::copy(q,q+7,reference.begin());
            }
        }
        if(guarding){
            for(int j=0;j<7;j++){
                if(std::abs(q[j]-reference[j])>=1.5*kDeg2Rad)return trip(Excursion,j);
                if(std::abs(dq[j])>=.45)return trip(Speed,j);
            }
            if(latched && latched_age_s>=kSettleGraceS)guarding=false;
        }
        bool was=latched;
        if(enable_intent){
            // Elbow only. Require growing deflection against a sustained restoring torque.
            double e=q[3]-anchor[3], restoring=tau_eq[3]-tau[3];
            if(latched && !guarding && latched_age_s>=kSettleGraceS && w==1 &&
               std::abs(e)>=.0045*breakout && std::copysign(1.,e)*restoring>.20*breakout){
                if(push_time==0 || push_start*e<=0){push_start=e;push_time=0;}
                push_time+=dt;
                if(push_time>=.10){
                    if(std::abs(e)-std::abs(push_start)>.0007)force_release();
                    push_time=0;
                }
            }else push_time=0;
        }
        auto eq=tau_eq;
        ArmChannel::step(q,dq,tau,g,dt,mode,scale,breakout,w,out);
        if(enable_damped){
            // Deceleration damping on elbow while fully unlocked (no release cue).
            double v=dq_filt[3];
            if(!latched && blend==0 && v*dq[3]>0){
                double decel=std::clamp((.80*std::abs(v)-std::abs(dq[3])-.02)/.04,0.,1.);
                out[3].kd+=w*decel*(kKdHold[3]-kKdDrag[3]);
            }
        }
        if(was && latched && latched_age_s>=kSettleGraceS)
            for(int j=0;j<7;j++)if(std::abs(anchor[j]-q[j])>=learn)tau_eq[j]=eq[j];
        if(was && !latched) {guarding=false;stopped=0;}
        if(!was && latched && !guarding){
            guarding=true; reference=anchor;
        }
    }
};
}
