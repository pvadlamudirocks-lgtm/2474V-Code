#pragma once
#include "auton_commands.hpp"
#include <cmath>
namespace skills18 {
using robot::auton::Pose;
inline constexpr Pose start{0.f,0.132f,-0.05f};
inline constexpr Pose goal{2.615f,53.587f,-4.33f};
inline constexpr double clearance=322.82, score=-24.43;
inline constexpr double min_target=score, lower_stop=score, feedback_floor=score-4.0;
inline constexpr float approach_distance=8.f, transit_speed=55.f, approach_speed=25.f;
inline constexpr unsigned toggle_ms=395;
inline Pose staging(){const double a=goal.heading*0.017453292519943295;return {float(goal.x-approach_distance*std::sin(a)),float(goal.y-approach_distance*std::cos(a)),goal.heading};}
inline bool goalEnvelope(Pose actual){
 const double a=goal.heading*0.017453292519943295;
 const double dx=actual.x-goal.x,dy=actual.y-goal.y;
 return std::isfinite(actual.heading)&&std::hypot(dx,dy)<=1.0&&
 std::abs(std::remainder(double(actual.heading-goal.heading),360.0))<=4.0&&dx*std::sin(a)+dy*std::cos(a)<=0.4;
}
}
