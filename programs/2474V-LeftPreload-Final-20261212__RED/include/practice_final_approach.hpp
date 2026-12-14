#pragma once
#include "auton_commands.hpp"
#include <algorithm>
#include <cmath>
namespace robot::auton {
// Unloaded, supervised practice only. Final straight approach, after a
// separately planned alignment. No odometry resets or native motion chaining.
struct FinalApproachOutput { bool valid=false, arrived=false; int left=0,right=0; };
inline FinalApproachOutput finalApproachOutput(Pose actual,Pose target,float maxForward=8.f){
    if(!std::isfinite(maxForward)||maxForward<8.f||maxForward>10.5f)return {};
    if(!std::isfinite(actual.x)||!std::isfinite(actual.y)||!std::isfinite(actual.heading)||
       !std::isfinite(target.x)||!std::isfinite(target.y)||!std::isfinite(target.heading))return {};
    constexpr double rad=3.14159265358979323846/180.;
    const double dx=target.x-actual.x,dy=target.y-actual.y,h=target.heading*rad;
    const double forward=dx*std::sin(h)+dy*std::cos(h);
    const double lateral=dx*std::cos(h)-dy*std::sin(h);
    const double heading=std::remainder(double(target.heading-actual.heading),360.);
    // No large turns or blind recovery near a goal. Corridor must be surveyed.
    if(forward>maxForward||forward< -0.8||std::abs(lateral)>1.25||std::abs(heading)>20.)return {};
    const double xy=std::hypot(dx,dy);
    if(xy<=0.65&&std::abs(heading)<=4.)return {true,true,0,0};
    // Near target, rotate only after XY is within the intended capture radius.
    // A lateral-only miss outside that radius cannot be fixed by a straight line.
    if(std::abs(forward)<=0.28&&xy>0.65)return {};
    const double linear=xy<=0.65?0.:std::copysign(std::clamp(9.*std::abs(forward),17.,40.),forward);
    const double aim=xy<=0.65?0.:std::clamp(std::atan2(lateral,std::max(std::abs(forward),2.5))/rad,-12.,12.)*std::clamp(std::abs(forward)/2.5,0.,1.)*(forward>=0?1.:-1.);
    const double error=std::remainder(heading+aim,360.);
    // Break static friction for a heading-only correction; still capped at 22.
    const double turn=xy<=0.65?std::copysign(std::clamp(1.8*std::abs(error),19.,22.),error):std::clamp(1.8*error,-18.,18.);
    const double l=linear+turn,r=linear-turn;
    const double scale=std::max(1.,std::max(std::abs(l),std::abs(r))/45.);
    return {true,false,int(std::lround(l/scale)),int(std::lround(r/scale))};
}
inline bool finalApproachAccepted(Pose actual,Pose target){
    return std::isfinite(actual.x)&&std::isfinite(actual.y)&&std::isfinite(actual.heading)&&
      std::isfinite(target.x)&&std::isfinite(target.y)&&std::isfinite(target.heading)&&
      std::hypot(actual.x-target.x,actual.y-target.y)<=0.75&&
      std::abs(std::remainder(double(actual.heading-target.heading),360.))<=4.;
}
}
