// Bounded lowstate diagnostics. Never infer robot identity from mode alone.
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
    auto start=Clock::now(),first=start;
    double gap=0;
    std::array<uint32_t,14> flags{};
    while(Clock::now()-start<12s){
        auto samples=reader.take();
        for(auto i=samples.begin();i!=samples.end();++i){
            if(!i->info().valid()) continue;
            auto &s=i->data();
            auto now=Clock::now(),prev=f.last;
            if(!f.unique) for(int j:{29,30}){ auto &m=s.motor_state().at(j); std::cout<<"slot="<<j<<" q="<<m.q()<<" tau="<<m.tau_est()<<" flags="<<m.motorstate()<<std::endl; }
            unsigned old=f.unique;
            if(auto e=f.ingest(i->info().publication_handle().delegate().handle(),s,now))
                throw std::runtime_error(e);
            if(!old){
                first=now;
                auto p=dds_get_matched_publication_data(reader.delegate()->get_ddsc_entity(),f.source);
                if(!p) throw std::runtime_error("missing publisher metadata");
                std::cout<<"GUID=";
                for(auto b:p->key.v) std::cout<<std::hex<<std::setfill('0')<<std::setw(2)<<unsigned(b);
                std::cout<<std::dec<<" mode_machine="<<f.mode<<std::endl;
                dds_builtintopic_free_endpoint(p);
            }else if(old!=f.unique) gap=std::max(gap,std::chrono::duration<double,std::milli>(now-prev).count());
            for(int j=15;j<=28;j++){
                if(!std::isfinite(f.dq[j])||!std::isfinite(f.tau[j])) throw std::runtime_error("invalid motor data");
                flags[j-15]|=f.motor[j];
            }
        }
        if(f.unique && Clock::now()-f.last>500ms) throw std::runtime_error("stale stream");
        if(f.unique>1 && f.last-first>=3s){
            std::cout<<"ticks="<<f.unique<<" Hz="<<(f.unique-1)/std::chrono::duration<double>(f.last-first).count()
                     <<" max_read_gap_ms="<<gap<<" repeats="<<f.repeats<<" changed="<<f.changed<<std::endl;
            std::cout<<"index q_rad dq_rad_s tau_est motor_flags_or"<<std::endl;
            for(int j=15;j<=28;j++) std::cout<<j<<" "<<f.q[j]<<" "<<f.dq[j]<<" "<<f.tau[j]<<" "<<flags[j-15]<<std::endl;
            return 0;
        }
        std::this_thread::sleep_for(350us);
    }
    throw std::runtime_error("no continuous stream");
} catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 3;}
