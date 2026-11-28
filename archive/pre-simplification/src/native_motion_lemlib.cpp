#include "native_motion_lemlib.hpp"
#include "pros/misc.hpp"
#include "pros/error.h"
namespace robot::navigation {
namespace {
lemlib::AngularDirection angular(Direction d){
    switch(d){case Direction::clockwise:return lemlib::AngularDirection::CW_CLOCKWISE;
    case Direction::counterclockwise:return lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
    default:return lemlib::AngularDirection::AUTO;}
}
}
lemlib::MoveToPointParams point_params(const Command& c){
    lemlib::MoveToPointParams p{};p.forwards=c.forwards;p.maxSpeed=c.max_speed;p.minSpeed=c.min_speed;p.earlyExitRange=c.early_exit;return p;
}
lemlib::MoveToPoseParams pose_params(const Command& c){
    lemlib::MoveToPoseParams p{};p.forwards=c.forwards;p.maxSpeed=c.max_speed;p.minSpeed=c.min_speed;p.earlyExitRange=c.early_exit;p.lead=c.lead;p.horizontalDrift=c.horizontal_drift;return p;
}
lemlib::TurnToHeadingParams turn_params(const Command& c){
    lemlib::TurnToHeadingParams p{};p.direction=angular(c.direction);p.maxSpeed=c.max_speed;p.minSpeed=c.min_speed;p.earlyExitRange=c.early_exit;return p;
}
lemlib::SwingToHeadingParams swing_params(const Command& c){
    lemlib::SwingToHeadingParams p{};p.direction=angular(c.direction);p.maxSpeed=c.max_speed;p.minSpeed=c.min_speed;p.earlyExitRange=c.early_exit;return p;
}
bool LemLibBackend::execute(const Command& c,const std::atomic<bool>& cancellation){
    // Intentional hard lock. The code below is type checked, but cannot run in
    // this phase. Do NOT remove gate to test; native output guard and ownership
    // integration must first be reviewed. Cancellation during a call is NOT wired.
    static_assert(!native_output_qualified,"Review native motion safety before enabling");
    if(!native_output_qualified)return false;
    if(!valid(c)||cancellation.load(std::memory_order_acquire)||pros::competition::is_disabled()||!pros::competition::is_autonomous())return false;
    switch(c.kind){
    case Kind::point:chassis_.moveToPoint(c.x,c.y,c.timeout_ms,point_params(c),false);break;
    case Kind::pose:chassis_.moveToPose(c.x,c.y,c.heading,c.timeout_ms,pose_params(c),false);break;
    case Kind::turn:chassis_.turnToHeading(c.heading,c.timeout_ms,turn_params(c),false);break;
    case Kind::swing:chassis_.swingToHeading(c.heading,c.lock_left?lemlib::DriveSide::LEFT:lemlib::DriveSide::RIGHT,c.timeout_ms,swing_params(c),false);break;
    }
    return !cancellation.load(std::memory_order_acquire); // native return, NOT success/arrival
}
bool LemLibBackend::stop(){
    if(!native_output_qualified)return false; // no writes while locked; no false clean acknowledgement
    const auto l=left_.move_voltage(0);const auto r=right_.move_voltage(0);
    return l==PROS_SUCCESS&&r==PROS_SUCCESS;
}
}
