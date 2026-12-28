// Read requests only. No DDS, setters, calibration, reset or test motions.
#include <cstdint>
#include <iostream>
#include <memory>
#include "stark-sdk.h"

static bool query(const char* side, const char* port, uint8_t id, int expected_sku) {
    std::cout << side << " " << port << " id=" << int(id) << std::endl;
    std::unique_ptr<DeviceHandler, decltype(&modbus_close)> bus(modbus_open(port,460800),modbus_close);
    if (!bus) { std::cerr<<"open failed\n"; return false; }
    std::unique_ptr<CDeviceInfo, decltype(&free_device_info)> info(
        stark_get_device_info(bus.get(),id),free_device_info);
    if (!info) { std::cerr<<"no device info\n"; return false; }
    int hw=int(info->hardware_type), sku=int(info->sku_type);
    std::cout<<"hardware="<<hw<<" sku="<<sku<<" firmware="
             <<(info->firmware_version ? info->firmware_version : "unknown")<<std::endl;
    if(hw!=6 || sku!=expected_sku){std::cerr<<"unexpected device, skipping motor read\n";return false;}
    std::unique_ptr<CMotorStatusData,decltype(&free_motor_status_data)> state(
        stark_get_motor_status(bus.get(),id),free_motor_status_data);
    if(!state){std::cerr<<"no motor status\n";return false;}
    std::cout<<"positions_raw";
    for(int i=0;i<6;i++) std::cout<<" "<<state->positions[i];
    std::cout<<std::endl;
    return true;
}
int main(){
    init_logging(LogLevel::LOG_LEVEL_ERROR);
    bool left=query("left","/dev/ttyUN0",126,2);
    bool right=query("right","/dev/ttyUN1",127,1);
    return left && right ? 0 : 1;
}
