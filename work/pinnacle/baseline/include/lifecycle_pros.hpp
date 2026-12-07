#pragma once
#include "robot_lifecycle.hpp"
#include "driver_pros_adapter.hpp"
#include "mechanisms_pros_adapter.hpp"
namespace robot::lifecycle {
class ProsButtons final : public Buttons {
public:
    explicit ProsButtons(pros::Controller& controller):controller_(controller){}
    std::optional<mechanisms::DriverInput> read() override;
private:
    pros::Controller& controller_;
};
// Composition only: borrows EXISTING handles, creates no hardware/task.
// Do not instantiate alongside NativeChassisConfiguration or any navigation writer.
// Main remains disconnected until reviewed hardware commissioning.
class ProsDriverOnlyRuntime final {
public:
    ProsDriverOnlyRuntime(pros::MotorGroup& left,pros::MotorGroup& right,pros::Controller& controller,
                          const std::uint32_t& epoch,pros::Motor& lift_top,pros::Motor& lift_left,
                          pros::Motor& lift_right,pros::Rotation& lift_sensor,pros::Motor& toggle)
        : drive_(left,right,controller,epoch),mech_(lift_top,lift_left,lift_right,lift_sensor,toggle),
          buttons_(controller),runtime_(drive_,mech_,buttons_){}
    ProsDriverOnlyRuntime(const ProsDriverOnlyRuntime&)=delete;
    ProsDriverOnlyRuntime& operator=(const ProsDriverOnlyRuntime&)=delete;
    bool initialize(Qualification q){return runtime_.initialize(q);}
    bool tick(){return runtime_.tick();}
    bool halt(){return runtime_.halt();}
    Status status()const{return runtime_.status();}
private:
    driver::ProsHardware drive_;
    mechanisms::ProsHardware mech_;
    ProsButtons buttons_;
    DriverOnlyRuntime runtime_;
};
}
