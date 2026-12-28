// Look only at DDS publication metadata, without creating command endpoints.
#include <dds/dds.h>
#include <cstdio>
#include <regex>
#include <chrono>
int main(){
    const auto participant=dds_create_participant(0,nullptr,nullptr);
    if(participant<0) return 2;
    auto reader=dds_create_reader(participant,DDS_BUILTIN_TOPIC_DCPSPUBLICATION,nullptr,nullptr);
    if(reader<0) return 3;
    std::regex wanted("/sport/|hand|brainco|revo|linker|dex3|lowstate|finger|o6|inspire",std::regex::icase);
    auto end=std::chrono::steady_clock::now()+std::chrono::seconds(20);
    while(std::chrono::steady_clock::now()<end){
        void* samples[64]={};
        dds_sample_info_t info[64];
        int n=dds_take(reader,samples,info,64,64);
        if(n<0) return 4;
        for(int i=0;i<n;i++){
            if(!info[i].valid_data) continue;
            auto p=static_cast<dds_builtintopic_endpoint_t*>(samples[i]);
            if(!std::regex_search(p->topic_name,wanted) && !std::regex_search(p->type_name,std::regex("HandState|MotorStates"))) continue;
            for(auto b:p->key.v) printf("%02x",unsigned(b));
            printf(" %s %s\n",p->topic_name,p->type_name);
        }
        if(n) dds_return_loan(reader,samples,n);
        dds_sleepfor(DDS_MSECS(50));
    }
    dds_delete(participant);
}
