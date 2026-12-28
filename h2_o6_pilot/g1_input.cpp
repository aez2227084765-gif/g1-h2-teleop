// Receive-only G1 arm stream. Reject source/mode changes and invalid motor feedback.
#define FEEDBACK_TEST
#define G1_FOLLOW
#include "../g1-bimanual-lab/lowstate_reader.cpp"
int main(int argc,char** argv) try {
    if(argc!=2) return 2;
    auto factory=unitree::robot::ChannelFactory::Instance();
    factory->Init(0,argv[1]);
    auto base_channel=factory->CreateRecvChannel<State>("rt/lowstate",[](const void*){},0);
    auto base=base_channel->GetReader()->GetNative();
    auto sub=base.subscriber();
    dds::topic::Topic<State> topic(sub.participant(),"rt/lowstate");
    auto qos=base.qos();
    qos<<dds::core::policy::History::KeepLast(256);
    dds::sub::DataReader<State> reader(sub,topic,qos);
    Feedback f;
    auto start=Clock::now(),last=start;
    unsigned sent=0;
    while(std::cout){
        auto samples=reader.take();
        for(auto i=samples.begin();i!=samples.end();++i){
            if(!i->info().valid())continue;
            auto &s=i->data();
            if(auto e=f.ingest(i->info().publication_handle().delegate().handle(),s,Clock::now()))
                throw std::runtime_error(e);
            if(f.mode!=5)throw std::runtime_error("unexpected G1 machine type");
            for(int j=15;j<=28;j++){
                const auto &v=s.motor_state().at(j);
                if(v.motorstate()||!std::isfinite(v.dq())||!std::isfinite(v.tau_est()))
                    throw std::runtime_error("invalid motor feedback");
            }
        }
        auto now=Clock::now();
        if(f.unique?now-f.last>200ms:now-start>8s)throw std::runtime_error("G1 feedback timeout");
        if(sent!=f.unique && now-last>=10ms){
            std::cout<<std::setprecision(14)<<std::chrono::duration<double>(f.last.time_since_epoch()).count()<<' '<<f.tick;
            for(int j=15;j<=28;++j)std::cout<<' '<<f.q[j];
            std::cout<<std::endl;
            last=now;sent=f.unique;
        }
        std::this_thread::sleep_for(350us);
    }
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 3;}
