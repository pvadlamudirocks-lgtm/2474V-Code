#pragma once
#include "auton_commands.hpp"
#include <array>
#include <cmath>
namespace robot::auton {
struct NativeStationarity {
    bool authorized=false, feedback_valid=false, motion_active=true;
    int left_command=0,right_command=0;
    Pose pose{};
    std::array<double,4> rpm{};
};
inline bool stationaryFeedback(const NativeStationarity& s){
    if(!s.authorized||!s.feedback_valid||s.motion_active||s.left_command||s.right_command||
       !std::isfinite(s.pose.x)||!std::isfinite(s.pose.y)||!std::isfinite(s.pose.heading))return false;
    for(double rpm:s.rpm)if(!std::isfinite(rpm)||std::abs(rpm)>5.0)return false;
    return true;
}
}
