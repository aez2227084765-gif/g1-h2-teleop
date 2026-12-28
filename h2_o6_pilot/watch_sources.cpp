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
    auto rd=reader.delegate()->get_ddsc_entity();
    std::map<dds_instance_handle_t,unsigned> counts;
    std::map<dds_instance_handle_t,int> modes;
    auto start=Clock::now(),next=start+1s;
    for(int sec=1;sec<=12;){
        auto batch=reader.take();
        for(auto it=batch.begin();it!=batch.end();++it){
            if(!it->info().valid())continue;
            auto id=it->info().publication_handle().delegate().handle();
            counts[id]++;
            modes[id]=it->data().mode_machine();
        }
        if(Clock::now()>=next){
            dds_instance_handle_t ids[32];
            auto n=dds_get_matched_publications(rd,ids,32);
            if(n<0||n>32)throw std::runtime_error("publication query failed");
            std::cout<<sec++<<"s matched="<<n;
            for(int j=0;j<n;j++){
                auto id=ids[j];
                auto p=dds_get_matched_publication_data(rd,id);
                if(!p)continue;
                std::cout<<" ";
                for(auto b:p->key.v)std::cout<<std::hex<<std::setfill('0')<<std::setw(2)<<unsigned(b);
                dds_builtintopic_free_endpoint(p);
                std::cout<<std::dec<<" frames="<<counts[id];
                if(counts[id])std::cout<<" mode="<<modes[id];
                counts.erase(id);
            }
            for(auto &x:counts)std::cout<<" departed_frames="<<x.second;
            std::cout<<std::endl;
            counts.clear();
            next+=1s;
        }
        std::this_thread::sleep_for(500us);
    }
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 3;}
