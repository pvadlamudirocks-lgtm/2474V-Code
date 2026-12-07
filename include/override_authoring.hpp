#pragma once
#include "pinnacle_authoring.hpp"

// Parameter grouping only. Values must come from actual qualification.
// No route selection, qualification, or new actuator ownership.
namespace robot::override_author {
using namespace robot::pinnacle;
struct MotionProfile {
 double straight_speed=unknown, turn_speed=unknown;
 robot::auton::MoveToPoseParams pose{.maxSpeed=static_cast<float>(unknown)};
};
struct Profiles {
 MotionProfile fast_transit{}, controlled_approach{}, precision{}, loaded{};
};
constexpr Stage straight(Pose from,Pose to,unsigned timeout,const MotionProfile& profile,double corridor,double clearance,bool reverse=false){
 return author::straight(from,to,timeout,profile.straight_speed,corridor,clearance,reverse);
}
constexpr Stage turn(Pose at,unsigned timeout,const MotionProfile& profile,double clearance,Region goal={},Region pickup={}){
 return author::turn(at,timeout,profile.turn_speed,clearance,goal,pickup);
}
constexpr Stage boomerang(Pose from,Pose to,unsigned timeout,const MotionProfile& profile,Navigation navigation,bool reverse=false,Region goal={},Region pickup={}){
 navigation.motion=profile.pose;
 navigation.motion.forwards=!reverse;
 return author::boomerang(from,to,timeout,navigation,goal,pickup);
}
constexpr Stage transitRaise(Pose from,Pose to,unsigned timeout,const MotionProfile& profile,double corridor,double entry_lift,double target_lift,double clearance,double trigger,bool reverse=false){
 return author::transitRaise(from,to,timeout,profile.straight_speed,corridor,entry_lift,target_lift,clearance,trigger,reverse);
}
// Pass static-lifetime stages only. Caller must separately set measured limits,
// optional cycle time budget, and physical qualification flags. No implied approval.
template<std::size_t N> constexpr Plan bindStages(Plan plan,const std::array<Stage,N>& stages){
 static_assert(N>0&&N<=64,"offline executor stage bound");
 plan.stages=stages.data();plan.count=static_cast<unsigned>(N);return plan;
}
template<std::size_t N> Plan bindStages(Plan,const std::array<Stage,N>&&)=delete;
}
