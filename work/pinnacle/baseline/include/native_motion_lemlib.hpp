#pragma once
#include "native_motion.hpp"
#include "lemlib/api.hpp"
#include "pros/motor_group.hpp"
namespace robot::navigation {
// Deliberately unqualified. Neither a boolean in robot_config nor a route can
// activate this backend; reviewed code changes and native output safety are required.
inline constexpr bool native_output_qualified=false;
// Pure parameter mapping, no device construction or movement.
lemlib::MoveToPointParams point_params(const Command& c);
lemlib::MoveToPoseParams pose_params(const Command& c);
lemlib::TurnToHeadingParams turn_params(const Command& c);
lemlib::SwingToHeadingParams swing_params(const Command& c);
// Borrowed handles only. Future single native worker exclusively owns this object.
class LemLibBackend final:public Backend {
public:
    LemLibBackend(lemlib::Chassis& chassis,pros::MotorGroup& left,pros::MotorGroup& right)
      :chassis_(chassis),left_(left),right_(right){}
    LemLibBackend(const LemLibBackend&)=delete;
    LemLibBackend& operator=(const LemLibBackend&)=delete;
    bool execute(const Command& c,const std::atomic<bool>& cancellation)override;
    bool stop()override;
private:
    lemlib::Chassis& chassis_;pros::MotorGroup& left_;pros::MotorGroup& right_;
};
}
