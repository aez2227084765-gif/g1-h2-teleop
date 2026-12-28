// Serial queries only. No setters, mode changes or DDS endpoints.
#include <cstdint>
#include <iostream>
#include <memory>
#include <chrono>
#include <thread>
#include <stdexcept>
#include "stark-sdk.h"
using namespace std::chrono;
using Clock=steady_clock;
struct Hand {
    uint8_t id;
    std::unique_ptr<DeviceHandler,decltype(&modbus_close)> bus;
    Hand(const char* path,uint8_t address,int sku):id(address),bus(modbus_open(path,460800),modbus_close){
        if(!bus) throw std::runtime_error(path);
        std::unique_ptr<CDeviceInfo,decltype(&free_device_info)> info(stark_get_device_info(bus.get(),id),free_device_info);
        if(!info || int(info->hardware_type)!=6 || int(info->sku_type)!=sku)
            throw std::runtime_error("device or side mismatch");
    }
    void sample(Clock::time_point start,std::ostream& row){
        auto raw=stark_get_motor_status(bus.get(),id);
        std::unique_ptr<std::remove_pointer_t<decltype(raw)>,decltype(&free_motor_status_data)> state(raw,free_motor_status_data);
        if(!state) throw std::runtime_error(id==126?"left timeout":"right timeout");
        row<<','<<duration_cast<microseconds>(Clock::now()-start).count();
        for(int i=0;i<6;i++) row<<','<<int(state->positions[i])<<','<<int(state->speeds[i])<<','<<int(state->currents[i]);
    }
};
#include <sstream>
int main() try {
    init_logging(LogLevel::LOG_LEVEL_ERROR);
    Hand left("/dev/ttyUN0",126,2),right("/dev/ttyUN1",127,1);
    auto start=Clock::now();
    for(int i=0;i<600;i++){
        auto tick=Clock::now();
        std::ostringstream row;
        row<<i;
        left.sample(start,row);
        right.sample(start,row);
        std::cout<<row.str()<<std::endl;
        if(!std::cout) return 1;
        std::this_thread::sleep_until(tick+milliseconds(50));
    
    }
    return 0;
} catch(const std::exception& e){std::cerr<<"Revo: "<<e.what()<<std::endl;return 1;}
