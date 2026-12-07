#pragma once
#include "mechanisms.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
namespace robot::mechanisms {
// Borrow existing single-owner devices. Does not construct or configure hardware.
class ProsHardware final : public Hardware {
public:
    ProsHardware(pros::Motor& top,pros::Motor& left,pros::Motor& right,pros::Rotation& sensor,pros::Motor& toggle)
        : top_(top),left_(left),right_(right),sensor_(sensor),toggle_(toggle) {}
    Mode mode() override;
    bool healthy() override;
    bool prepare_lift() override;
    bool reset_lift_position() override;
    double lift_position() override;
    bool write_lift(LiftOutput out) override;
    bool write_toggle(int command) override;
    bool write_claw(bool open) override;
private:
    pros::Motor &top_,&left_,&right_;
    pros::Rotation& sensor_;pros::Motor& toggle_;
    bool claw_configured_=false,reset_attempted_=false;
};
}
