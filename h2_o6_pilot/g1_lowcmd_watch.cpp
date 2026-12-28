#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <sstream>
#include <thread>
#include <dds/dds.h>
#include <unitree/idl/hg/LowCmd_.hpp>

#include <unitree/robot/channel/channel_factory.hpp>
using Clock = std::chrono::steady_clock;
using State = unitree_hg::msg::dds_::LowCmd_;
using namespace std::chrono_literals;
// Read-only: distinguish discovered writers from senders of actual samples.
struct Sample {
    unsigned frames=0;
    State last{};
    void add(const State& s){++frames; last=s;}
};
using Handle = dds_instance_handle_t;
struct Source {
    Sample stats;
    std::string guid;
    unsigned seen=0;
};
void discover(dds_entity_t rd, std::map<Handle,Source>& sources){
    Handle ids[32]{};
    auto n=dds_get_matched_publications(rd,ids,32);
    if(n<0 || n>32) throw std::runtime_error("DDS discovery failed");
    for(int i=0;i<n;i++){
        auto& src=sources[ids[i]];
        ++src.seen;
        auto p=dds_get_matched_publication_data(rd,ids[i]);
        if(!p) continue;
        std::ostringstream out;
        for(auto b:p->key.v) out<<std::hex<<std::setfill('0')<<std::setw(2)<<unsigned(b);
        src.guid=out.str();
        dds_builtintopic_free_endpoint(p);
    }
}
int main(int argc,char** argv) {
    if(argc!=2) return 2;
    auto factory=unitree::robot::ChannelFactory::Instance();
    factory->Init(0,argv[1]);
    // The SDK callback strips SampleInfo. Use its participant and a separate
    // buffered reader to retain each sample's publication handle.
    auto channel=factory->CreateRecvChannel<State>("rt/lowcmd",[](const void*){},0);
    auto base=channel->GetReader()->GetNative();
    auto subscriber=base.subscriber();
    dds::topic::Topic<State> topic(subscriber.participant(),"rt/lowcmd");
    auto qos=base.qos();
    qos << dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<State> reader(subscriber,topic,qos);
    auto rd=reader.delegate()->get_ddsc_entity();
    std::map<Handle,Source> sources;
    std::this_thread::sleep_for(2s);
    discover(rd,sources);
    reader.take();
    auto start=Clock::now();
    for(int i=1;i<=5;i++){
        while(Clock::now()<start+std::chrono::seconds(i)){
            auto samples=reader.take();
            for(auto it=samples.begin();it!=samples.end();++it){
                if(!it->info().valid()) continue;
                auto id=it->info().publication_handle().delegate().handle();
                sources[id].stats.add(it->data());
            }
            std::this_thread::sleep_for(250us);
        }
        discover(rd,sources);
    }
    auto end=Clock::now();
    std::cout<<"lowcmd sources="<<sources.size()<<std::fixed<<std::setprecision(2)<<std::endl;
    for(const auto& item:sources){
        const auto& src=item.second;
        const auto& s=src.stats;
        std::cout<<"GUID="<<src.guid<<" seen="<<src.seen<<"/6 frames="<<s.frames<<std::endl;
        if(!s.frames) continue;
        std::cout<<"Hz="<<s.frames/std::chrono::duration<double>(end-start).count()
                 <<" mode_machine="<<int(s.last.mode_machine());
        for(int j:{15,20,27}) {
            const auto& m=s.last.motor_cmd().at(j);
            std::cout<<" joint "<<j<<" kp="<<m.kp()<<" kd="<<m.kd()<<" ff="<<m.tau();
        }
        std::cout<<std::endl;
    }
    std::_Exit(sources.empty()?3:0);
}
