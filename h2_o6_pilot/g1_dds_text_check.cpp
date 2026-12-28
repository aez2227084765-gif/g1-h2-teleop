// Diagnostic only: private string topic, no motor IDL or motion RPC.
#include <unitree/idl/ros2/String_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <dds/dds.h>
#include <atomic>
#include "g1_spdp.hpp"
#include <thread>
#include <iostream>
using namespace std::chrono_literals;
using Text=std_msgs::msg::dds_::String_;
constexpr char kTextTopic[]="rt/ann_lab/g1_text_probe_20261227";
int main(int argc,char** argv){
    if(argc!=2)return 2;
    std::string role=argv[1];
    bool unicast=role=="spdp";
    bool tx=role=="laptop" || unicast;
    if(!tx && role!="orin")return 2;
    auto f=unitree::robot::ChannelFactory::Instance();
    std::unique_ptr<G1DiagnosticDDS> diag;
    if(unicast) diag.reset(new G1DiagnosticDDS("enx00e04c680568"));
    else f->Init(0,tx?"enx00e04c680568":"eth0");
    std::atomic<int> small{0},large{0};
    auto cb=[&](const void* ptr){
        auto& x=static_cast<const Text*>(ptr)->data();
        if(x.find("ann-probe-")==0)(x.size()<100?small:large)++;
    };
    auto sub=unicast?diag->receive<Text>(kTextTopic,cb):f->CreateRecvChannel<Text>(kTextTopic,cb,0);
    if(tx){
        auto pub=unicast?diag->factory().CreateTopicChannel<Text>(kTextTopic):f->CreateSendChannel<Text>(kTextTopic);
        if(unicast)diag->factory().SetWriter(pub);
        auto wr=pub->GetWriter()->GetNative().delegate()->get_ddsc_entity();
        std::this_thread::sleep_for(2s);
        std::cout<<"matched="<<dds_get_matched_subscriptions(wr,nullptr,0)<<std::endl;
        for(int i=0;i<200;++i){
            Text x("ann-probe-"+std::to_string(i)+std::string(i%2?1000:10,'x'));
            if(!pub->Write(x,0))std::_Exit(4);
            std::this_thread::sleep_for(10ms);
        }
        std::this_thread::sleep_for(400ms);
    }else{
        std::cout<<"READY"<<std::endl;
        std::this_thread::sleep_for(7s);
    }
    std::cout<<role<<" short="<<small.load()<<"/100 long="<<large.load()<<"/100"<<std::endl;
    std::_Exit(small==100 && large==100?0:1);
}
