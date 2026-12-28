// Passive Orin observer: do NOT subscribe to lowcmd until controller is running.
// Shared LowState tick for approximate alignment, wire CRC for frame matching.
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/robot/channel/channel_factory.hpp>
#include <chrono>
#include <thread>
#include <iostream>
#include <vector>
using namespace std::chrono_literals;
using S=unitree_hg::msg::dds_::LowState_;
using C=unitree_hg::msg::dds_::LowCmd_;
using Clock=std::chrono::steady_clock;
template<class T> bool valid(const T& v) {
    return v.crc()==crc32_core((uint32_t*)&v,sizeof(T)/4-1);
}
struct Row {uint32_t tick,crc; uint64_t src; int mode,pr,enabled; float kp,ff18,ff20,ff27;};
int main(){
    auto f=unitree::robot::ChannelFactory::Instance();
    f->Init(0,"eth0");
    auto sc=f->CreateRecvChannel<S>("rt/lowstate",[](const void*){},0);
    auto base=sc->GetReader()->GetNative();
    auto sub=base.subscriber();
    auto qos=base.qos();qos<<dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<S> sr(sub,dds::topic::Topic<S>(sub.participant(),"rt/lowstate"),qos);
    uint32_t tick=0;
    int n=0,bad=0;
    uint64_t source=0;
    auto update=[&](){
        auto b=sr.take();
        for(auto i=b.begin();i!=b.end();++i)if(i->info().valid()){
            auto id=i->info().publication_handle().delegate().handle();
            auto& v=i->data();
            if(!valid(v)||v.mode_machine()!=5||(source && id!=source)){++bad;continue;}
            source=id;tick=v.tick();++n;
        }
    };
    auto until=Clock::now()+1500ms;
    while(Clock::now()<until && n<150){update();std::this_thread::sleep_for(1ms);}
    if(n<150||bad)std::_Exit(3);
    std::cout<<"READY"<<std::endl;
    std::string line;
    if(!std::getline(std::cin,line)||line!="WATCH")std::_Exit(4);
    sr.take();
    std::vector<Row> rows;rows.reserve(8000);
    dds::sub::DataReader<C> cr(sub,dds::topic::Topic<C>(sub.participant(),"rt/lowcmd"),qos);
    until=Clock::now()+5500ms;
    while(Clock::now()<until){
        update();
        auto b=cr.take();
        for(auto i=b.begin();i!=b.end();++i)if(i->info().valid()){
            auto& v=i->data();
            if(!valid(v)){++bad;continue;}
            auto& m=v.motor_cmd();int enabled=0;
            for(int k=0;k<29;k++)enabled+=m[k].mode()==1;
            rows.push_back({tick,v.crc(),i->info().publication_handle().delegate().handle(),v.mode_machine(),v.mode_pr(),enabled,m[18].kp(),m[18].tau(),m[20].tau(),m[27].tau()});
        }
        std::this_thread::sleep_for(350us);
    }
    std::cout<<"tick,crc,source,machine,pr,enabled,kp18,ff18,ff20,ff27\n";
    for(auto& r:rows)std::cout<<r.tick<<','<<r.crc<<','<<r.src<<','<<r.mode<<','<<r.pr<<','<<r.enabled<<','<<r.kp<<','<<r.ff18<<','<<r.ff20<<','<<r.ff27<<'\n';
    std::cout.flush();
    std::cerr<<"ORIN state="<<n<<" commands="<<rows.size()<<" invalid="<<bad<<std::endl;
    std::_Exit(rows.empty()||bad?5:0);
}
