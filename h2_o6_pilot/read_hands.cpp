#include <unitree/idl/hg/HandState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <chrono>
#include <iostream>
#include <iomanip>
#include <thread>
#include <cmath>
using Hand = unitree_hg::msg::dds_::HandState_;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
int main() try {
    auto factory=unitree::robot::ChannelFactory::Instance();
    factory->Init(0,"enx00e04c680568");
    auto left=factory->CreateRecvChannel<Hand>("rt/dex3/left/state",[](const void*){},0);
    auto right=factory->CreateRecvChannel<Hand>("rt/dex3/right/state",[](const void*){},0);
    auto ll=factory->CreateRecvChannel<Hand>("rt/lf/dex3/left/state",[](const void*){},0);
    auto rr=factory->CreateRecvChannel<Hand>("rt/lf/dex3/right/state",[](const void*){},0);
    auto make_reader=[](auto ch){
        auto r=ch->GetReader()->GetNative();
        auto qos=r.qos();
        qos<<dds::core::policy::History::KeepLast(128);
        qos<<dds::core::policy::Reliability::BestEffort();
        dds::topic::Topic<Hand> topic(r.subscriber().participant(),r.topic_description().name());
        return dds::sub::DataReader<Hand>(r.subscriber(),topic,qos);
    };
    auto l=make_reader(left),r=make_reader(right),lf=make_reader(ll),rf=make_reader(rr);
    auto start=Clock::now();
    std::cout<<"receive_us,side,writer_handle,count,q_raw...\n"<<std::setprecision(9);
    auto read=[&](auto& reader,const char* side){
        auto batch=reader.take();
        for(auto it=batch.begin();it!=batch.end();++it){
            if(!it->info().valid())continue;
            auto& v=it->data().motor_state();
            std::cout<<std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-start).count()<<','<<side<<','<<it->info().publication_handle().delegate().handle()<<','<<v.size();
            for(auto& m:v) std::cout<<','<<m.q();
            std::cout<<'\n';
        }
    };
    while(Clock::now()-start<20s){read(l,"left");read(r,"right");read(lf,"lf_left");read(rf,"lf_right");std::this_thread::sleep_for(1ms);}
    for(auto* reader:{&l,&r,&lf,&rf}) std::cerr<<reader->topic_description().name()<<" matched="<<reader->subscription_matched_status().current_count()<<" incompatible="<<reader->requested_incompatible_qos_status().total_count()<<"\n";
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
