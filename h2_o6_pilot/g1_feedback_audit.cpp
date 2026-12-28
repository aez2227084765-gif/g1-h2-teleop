// Passive DDS observer. No publishers, no service calls.
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/robot/channel/channel_factory.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <map>
#include <thread>
#include <type_traits>
#include "g1_spdp.hpp"
using namespace std::chrono_literals;
using S=unitree_hg::msg::dds_::LowState_;
using C=unitree_hg::msg::dds_::LowCmd_;
struct Stats {
    unsigned n=0,bad=0,repeats=0,backward=0,flags[29]{},changed[29]{},pr_change=0;
    uint32_t tick=0;
    double qnorm_min=10,qnorm_max=0;
    int first[29]{},pr=-1,machine=-1;
    double lo[29]{},hi[29]{},sum[29]{},peak[29]{};
    template<class T> void add(const T& x){
        if(x.crc()!=crc32_core((uint32_t*)&x,sizeof(T)/4-1)){++bad;return;}
        if(!n){machine=x.mode_machine();pr=x.mode_pr();}
        if(machine!=x.mode_machine()||pr!=x.mode_pr())++pr_change;
        if constexpr(std::is_same_v<T,S>){
            if(n && tick==x.tick())++repeats;
            if(n && int32_t(x.tick()-tick)<0)++backward;
            tick=x.tick();
            double norm=0;
            for(double q:x.imu_state().quaternion())norm+=q*q;
            norm=std::sqrt(norm);
            qnorm_min=std::min(qnorm_min,norm);
            qnorm_max=std::max(qnorm_max,norm);
        }
        for(int i=0;i<29;++i){
            double q,t;int mode;
            if constexpr(std::is_same_v<T,S>){
                const auto& m=x.motor_state()[i];q=m.q();t=m.tau_est();mode=m.mode();flags[i]|=m.motorstate();
            }else{
                const auto& m=x.motor_cmd()[i];q=m.q();t=m.tau();mode=m.mode();
                peak[i]=std::max({peak[i],std::abs(double(m.kp())),std::abs(double(m.kd()))});
            }
            if(!n){first[i]=mode;lo[i]=hi[i]=q;}
            if(first[i]!=mode)++changed[i];
            lo[i]=std::min(lo[i],q);hi[i]=std::max(hi[i],q);sum[i]+=t;
        }
        ++n;
    }
};
template<class T> void drain(dds::sub::DataReader<T>& r,std::map<uint64_t,Stats>& out){
    auto batch=r.take();
    for(auto it=batch.begin();it!=batch.end();++it)
        if(it->info().valid())out[it->info().publication_handle().delegate().handle()].add(it->data());
}
int main(int argc,char** argv){
    if(argc>2 || (argc==2 && std::string(argv[1])!="--spdp")) return 2;
    std::unique_ptr<G1DiagnosticDDS> diag;
    auto f=unitree::robot::ChannelFactory::Instance();
    if(argc==2)diag.reset(new G1DiagnosticDDS("enx00e04c680568"));
    else f->Init(0,"enx00e04c680568");
    auto s=diag?diag->receive<S>("rt/lowstate",[](const void*){}):f->CreateRecvChannel<S>("rt/lowstate",[](const void*){},0);
    auto c=diag?diag->receive<C>("rt/lowcmd",[](const void*){}):f->CreateRecvChannel<C>("rt/lowcmd",[](const void*){},0);
    auto base=s->GetReader()->GetNative();
    auto sub=base.subscriber();
    auto qos=base.qos();qos<<dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<S> sr(sub,dds::topic::Topic<S>(sub.participant(),"rt/lowstate"),qos);
    dds::sub::DataReader<C> cr(sub,dds::topic::Topic<C>(sub.participant(),"rt/lowcmd"),qos);
    std::map<uint64_t,Stats> states,cmds;
    std::this_thread::sleep_for(1s);
    sr.take();cr.take();
    auto end=std::chrono::steady_clock::now()+5s;
    while(std::chrono::steady_clock::now()<end){
        drain(sr,states);drain(cr,cmds);std::this_thread::sleep_for(400us);
    }
    for(auto group:{&states,&cmds})for(auto& [id,x]:*group){
        std::cout<<(group==&states?"state":"command")<<" id="<<id<<" valid="<<x.n<<" bad_crc="<<x.bad
                 <<" machine="<<x.machine<<" pr="<<x.pr<<" changes="<<x.pr_change;
        if(group==&states)std::cout<<" repeat="<<x.repeats<<" reversed="<<x.backward<<" imu_norm="<<x.qnorm_min<<".."<<x.qnorm_max;
        std::cout<<"\njoint mode mode_diff_frames flags_OR angle_range_deg avg_tau max_gain\n";
        if(x.n)for(int i=0;i<29;++i)std::cout<<i<<" "<<x.first[i]<<" "<<x.changed[i]<<" "<<x.flags[i]<<" "<<(x.hi[i]-x.lo[i])*57.29578<<" "<<x.sum[i]/x.n<<" "<<x.peak[i]<<"\n";
    }
    std::cout.flush();std::_Exit(states.size()==1 && states.begin()->second.n ? 0:1);
}
