#pragma once
#include "auton_commands.hpp"
#include <cmath>
namespace robot::auton {
// Non-contact stand-off only. Reuses the existing retreat transit envelope.
// Never use for wall exit, stack pickup, clamping, scoring or release.
inline bool stagingTransitAccepted(Pose actual,Pose target){
    return std::isfinite(actual.x)&&std::isfinite(actual.y)&&std::isfinite(actual.heading)&&
        std::isfinite(target.x)&&std::isfinite(target.y)&&std::isfinite(target.heading)&&
        std::hypot(actual.x-target.x,actual.y-target.y)<=1.5&&
        std::abs(std::remainder(double(actual.heading-target.heading),360.0))<=8.0;
}
}
