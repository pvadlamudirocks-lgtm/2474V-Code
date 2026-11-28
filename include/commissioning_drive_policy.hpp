#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdlib>
namespace robot::commissioning {
struct DriveInput { bool valid=false, allowed=false, held=false; int forward=0, turn=0; };
struct DriveOutput { int left=0,right=0; bool active=false; };
class DrivePolicy {
public:
    static constexpr int max_mv=2500;
    static constexpr std::uint32_t pulse_ms=1500;
    DriveOutput step(DriveInput in,std::uint32_t now) {
        if(!in.valid||!in.allowed||in.forward< -127||in.forward>127||in.turn< -127||in.turn>127){reset();return {};}
        const bool neutral=std::abs(in.forward)<=5&&std::abs(in.turn)<=5;
        if(!in.held){active_=false;released_=neutral;return {};}
        if(!active_){if(!released_||!neutral){released_=false;return {};}active_=true;released_=false;start_=now;}
        if(now-start_>=pulse_ms){reset();return {};}
        const int f=std::abs(in.forward)<=5?0:in.forward;
        const int t=std::abs(in.turn)<=5?0:in.turn;
        return {std::clamp(f+t,-127,127)*max_mv/127,std::clamp(f-t,-127,127)*max_mv/127,true};
    }
    void reset(){active_=released_=false;}
private:
    bool released_=false,active_=false;
    std::uint32_t start_=0;
};
}
