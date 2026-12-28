#pragma once
#include <unitree/common/dds/dds_factory_model.hpp>
#include <stdexcept>
// Process-local diagnostic transport. Only SPDP discovery can use multicast.
class G1DiagnosticDDS {
    unitree::common::DdsFactoryModel model;
public:
    explicit G1DiagnosticDDS(const std::string& iface) {
        if(iface!="enx00e04c680568") throw std::invalid_argument("unexpected G1 interface");
        model.Init(0,"<CycloneDDS><Domain Id=\"0\"><General><Interfaces>"
            "<NetworkInterface name=\""+iface+"\"/></Interfaces>"
            "<AllowMulticast>spdp</AllowMulticast></General></Domain></CycloneDDS>");
    }
    template<class T> auto receive(const std::string& name, std::function<void(const void*)> cb) {
        auto channel=model.CreateTopicChannel<T>(name);
        model.SetReader(channel,cb,0);
        return channel;
    }
    auto& factory(){return model;}
};
