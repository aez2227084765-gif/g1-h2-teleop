#define main run_probe
#include "revo_info.cpp"
#undef main
#include <cassert>
struct DeviceHandler {};
static DeviceHandler d;
static CDeviceInfo info{};
static CMotorStatusData feedback{};
static int scenario,reads;
void init_logging(LogLevel){}
DeviceHandler* modbus_open(const char*,uint32_t rate){assert(rate==460800);return &d;}
void modbus_close(DeviceHandler*){}
void free_device_info(CDeviceInfo*){}
void free_motor_status_data(CMotorStatusData*){}
CDeviceInfo* stark_get_device_info(DeviceHandler*,uint8_t id){
    info.hardware_type=static_cast<StarkHardwareType>(scenario==1?5:6);
    info.sku_type=static_cast<SkuType>(scenario==2?3:(id==126?2:1));
    return scenario==3?nullptr:&info;
}
CMotorStatusData* stark_get_motor_status(DeviceHandler*,uint8_t){++reads;return scenario==4?nullptr:&feedback;}
int main(){
    for(scenario=0;scenario<=4;++scenario){
        reads=0;
        int result=run_probe();
        assert((result==0)==(scenario==0));
        assert(reads==((scenario==0||scenario==4)?2:0));
    }
}
