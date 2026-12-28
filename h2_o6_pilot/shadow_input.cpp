// Receive-only dual-arm observer, compiled for one fixed robot role.
#define FEEDBACK_TEST
#define G1_FOLLOW
#include "../g1-bimanual-lab/lowstate_reader.cpp"
#include <unitree/dds_wrapper/common/crc.h>
#ifndef PC2_H2
#include <unitree/common/dds/dds_factory_model.hpp>
#endif
#ifdef PC2_H2
constexpr int expected=1;
#else
constexpr int expected=5;
#endif
int main(int argc,char** argv) try {
    if(argc!=2) return 2;
#ifdef PC2_H2
    auto factory=unitree::robot::ChannelFactory::Instance();
    factory->Init(0,argv[1]);
    auto base_channel=factory->CreateRecvChannel<State>("rt/lowstate",[](const void*){},0);
#else
    // SPDP discovery + unicast data: allows concurrent G1 subscribers (g1_gravity_hold + g1_h2_teleop) without multicast drops.
    unitree::common::DdsFactoryModel spdp_model;
    spdp_model.Init(0, "<CycloneDDS><Domain Id=\"0\"><General><Interfaces>"
        "<NetworkInterface name=\"" + std::string(argv[1]) + "\"/></Interfaces>"
        "<AllowMulticast>spdp</AllowMulticast></General></Domain></CycloneDDS>");
    auto base_channel = spdp_model.CreateTopicChannel<State>("rt/lowstate");
    spdp_model.SetReader(base_channel, [](const void*){}, 0);
#endif
    auto base=base_channel->GetReader()->GetNative();
    auto sub=base.subscriber();
    dds::topic::Topic<State> topic(sub.participant(),"rt/lowstate");
    auto qos=base.qos();
    qos<<dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<State> reader(sub,topic,qos);
    Feedback f;
    auto start=Clock::now(),last=start;
    unsigned sent=0; int pr=-1;
    while(std::cout){
        auto samples=reader.take();
        for(auto i=samples.begin();i!=samples.end();++i){
            if(!i->info().valid())continue;
            auto &s=i->data();
            if(s.crc()!=crc32_core(const_cast<uint32_t*>(reinterpret_cast<const uint32_t*>(&s)),sizeof(State)/4-1)) throw std::runtime_error("LowState CRC failed");
            if(auto e=f.ingest(i->info().publication_handle().delegate().handle(),s,Clock::now()))
                throw std::runtime_error(e);
            if(f.mode!=expected)throw std::runtime_error("unexpected robot machine type");
            if(pr!=-1 && pr!=s.mode_pr())throw std::runtime_error("mode_pr changed");
            pr=s.mode_pr();
            for(int j=0;j<=28;j++){
                const auto &v=s.motor_state().at(j);
                if(v.motorstate()||!std::isfinite(v.dq())||!std::isfinite(v.tau_est()))
                    throw std::runtime_error("invalid motor feedback");
            }
        }
        auto now=Clock::now();
        if(f.unique?now-f.last>200ms:now-start>15s)throw std::runtime_error("feedback timeout");
        if(sent!=f.unique && now-last>=10ms){
            std::cout<<std::setprecision(14)<<std::chrono::duration<double>(f.last.time_since_epoch()).count()<<' '<<f.tick;
            for(int j=15;j<=28;++j)std::cout<<' '<<f.q[j];
            for(int j=0;j<15;++j)std::cout<<' '<<f.q[j];
            std::cout<<' '<<pr<<std::endl;
            last=now;sent=f.unique;
        }
        std::this_thread::sleep_for(350us);
    }
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 3;}
