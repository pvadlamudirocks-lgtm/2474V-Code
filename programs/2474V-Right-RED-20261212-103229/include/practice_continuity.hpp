#pragma once
#include "practice_final_approach.hpp"
namespace robot::auton {
// Transit only: do not use for wall departure, pickup or release.
inline bool retreatTransitAccepted(Pose actual,Pose target){
    return std::isfinite(actual.x)&&std::isfinite(actual.y)&&std::isfinite(actual.heading)&&
      std::isfinite(target.x)&&std::isfinite(target.y)&&std::isfinite(target.heading)&&
      std::hypot(actual.x-target.x,actual.y-target.y)<=1.5&&
      std::abs(std::remainder(double(actual.heading-target.heading),360.))<=8.;
}
// Accept a near-capture rejection only inside the existing stopped scoring envelope.
inline FinalApproachOutput captureOrReject(FinalApproachOutput o,Pose actual,Pose target,bool clearance){
    if(!o.valid&&clearance&&finalApproachAccepted(actual,target))return {true,true,0,0};
    return o;
}
}
