#pragma once
#include <cmath>
#include <cstdint>
namespace g1_hold {
// A returned mode is a prerequisite, never proof of torque tracking.
struct FeedbackGate {
    enum class Result { waiting,ready,stop };
    bool seen=false,armed=false,failed=false;
    uint32_t previous=0;
    int stable=0;
    double advanced=0,last_elapsed=0;
    Result check(double elapsed,uint32_t tick,int count) {
        if (failed || !std::isfinite(elapsed) || elapsed<0.0 ||
            (seen && elapsed<last_elapsed) ||
            count<0 || count>29 || (armed && count!=29) ||
            (!armed && elapsed>=.300) ||
            (seen && (int32_t(tick-previous)<0 || elapsed-advanced>.050))) {
            failed=true;
            return Result::stop;
        }
        last_elapsed=elapsed;
        if(count!=29)stable=0;
        if(!seen || tick!=previous){
            seen=true; previous=tick; advanced=elapsed;
            // First feedback predates the initial damping write.
            if(!armed && elapsed>0.0 && count==29 && ++stable>=10)armed=true;
        }
        return armed?Result::ready:Result::waiting;
    }
};
}
