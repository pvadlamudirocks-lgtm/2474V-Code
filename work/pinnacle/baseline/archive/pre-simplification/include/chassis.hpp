#pragma once
#include "robot_config.hpp"
#include "lemlib/api.hpp"

namespace robot {
// Type-checked native plan, NOT constructible by application code in Phase 2A.
// No global instance, factory, or accessor. Missing geometry and lifecycle/output
// protections require a later reviewed change; changing a boolean cannot enable it.
class NativeChassisConfiguration final {
public:
    NativeChassisConfiguration() = delete;
    NativeChassisConfiguration(const NativeChassisConfiguration&) = delete;
    NativeChassisConfiguration& operator=(const NativeChassisConfiguration&) = delete;
private:
    // No defaults: later obtain qualified values from the centralized registry.
    struct QualifiedSettings {
        float track_width_in;
        float vertical_offset_in;   // Left negative, right positive.
        float horizontal_offset_in; // Behind negative, ahead positive.
        float horizontal_drift;
        bool vertical_reversed;     // Forward-positive travel.
        bool horizontal_reversed;   // LEFT-positive travel in LemLib 0.5.6.
        robot_config::ControllerPlan lateral;
        robot_config::ControllerPlan angular;
    };
    explicit NativeChassisConfiguration(const QualifiedSettings& settings);
    // Declaration order ensures every device precedes its consumers.
    pros::MotorGroup left_motors_;
    pros::MotorGroup right_motors_;
    pros::Imu imu_;
    pros::Rotation vertical_rotation_;
    pros::Rotation horizontal_rotation_;
    lemlib::TrackingWheel vertical_wheel_;
    lemlib::TrackingWheel horizontal_wheel_;
    lemlib::Drivetrain drivetrain_;
    lemlib::OdomSensors sensors_;
    lemlib::ControllerSettings lateral_settings_;
    lemlib::ControllerSettings angular_settings_;
    lemlib::Chassis chassis_;
};
const char* phase_status();
} // namespace robot

