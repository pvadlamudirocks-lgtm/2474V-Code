#pragma once
#include "auton_commands.hpp"
#include <cmath>
namespace robot::auton {
// Only for explicitly unloaded clear-space practice. Never turn blindly near
// a goal, back into an obstruction, reset odometry, or retry a large miss.
inline bool practiceApproachCorrection(Pose actual,Pose target){
    if(!std::isfinite(actual.x)||!std::isfinite(actual.y)||!std::isfinite(actual.heading)||
       !std::isfinite(target.x)||!std::isfinite(target.y)||!std::isfinite(target.heading))return false;
    const double dx=target.x-actual.x,dy=target.y-actual.y;
    const double error=std::hypot(dx,dy);
    const double h=actual.heading*3.14159265358979323846/180.0;
    const double forward=dx*std::sin(h)+dy*std::cos(h);
    const double lateral=dx*std::cos(h)-dy*std::sin(h);
    return error>0.75&&error<=2.0&&forward>0.0&&std::abs(lateral)<=0.25&&
        std::abs(std::remainder(double(actual.heading-target.heading),360.0))<=4.0;
}
}
