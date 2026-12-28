// Non-actuating A/B probe. No SDK command types, no system configuration changes.
#include <unitree/idl/ros2/String_.hpp>
#include <dds/dds.hpp>
#include <dds/dds.h>
#include <chrono>
#include <iostream>
#include <thread>
using namespace std::chrono_literals;
using Text=std_msgs::msg::dds_::String_;
int main(int argc,char**argv){
    if(argc!=2)return 2;
    std::string mode=argv[1];
    if(mode!="spdp" && mode!="default")return 2;
    std::string config="<CycloneDDS><Domain Id=\"0\"><General><Interfaces><NetworkInterface name=\"enx00e04c680568\"/></Interfaces><AllowMulticast>"+mode+"</AllowMulticast></General></Domain></CycloneDDS>";
    auto domain=dds_create_domain(0,config.c_str());
    if(domain<0)return 3;
    dds::domain::DomainParticipant p(0);
    dds::topic::Topic<Text> t(p,"rt/ann_lab/g1_text_probe_20261227");
    dds::pub::Publisher publisher(p);
    dds::pub::DataWriter<Text> w(publisher,t);
    dds::sub::Subscriber subscriber(p);
    dds::sub::DataReader<Text> r(subscriber,t);
    std::this_thread::sleep_for(2s);
    std::cout<<mode<<" matched="<<dds_get_matched_subscriptions(w.delegate()->get_ddsc_entity(),nullptr,0)<<std::endl;
    for(int i=0;i<200;++i){
        w.write(Text("ann-probe-"+std::to_string(i)+std::string(i%2?1000:10,'x')));
        std::this_thread::sleep_for(10ms);
    }
    std::this_thread::sleep_for(400ms);
    std::_Exit(0);
}
