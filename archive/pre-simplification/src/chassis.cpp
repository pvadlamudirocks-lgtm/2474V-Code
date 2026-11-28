#include "chassis.hpp"
#include <type_traits>

namespace robot {
namespace {
lemlib::ControllerSettings native_settings(const robot_config::ControllerPlan& p) {
    return {p.kP, p.kI, p.kD, p.anti_windup_range, p.small_error,
            p.small_error_timeout_ms, p.large_error, p.large_error_timeout_ms, p.slew};
}
}
// Compiled for API compatibility; inaccessible and NEVER called in Phase 2A.
NativeChassisConfiguration::NativeChassisConfiguration(const QualifiedSettings& s)
    : left_motors_({robot_config::drive::left_ports[0], robot_config::drive::left_ports[1]},
                   robot_config::drive::cartridge),
      right_motors_({robot_config::drive::right_ports[0], robot_config::drive::right_ports[1]},
                    robot_config::drive::cartridge),
      imu_(robot_config::odometry::imu_port),
      vertical_rotation_(s.vertical_reversed ? -robot_config::odometry::vertical_port
                                            : robot_config::odometry::vertical_port),
      horizontal_rotation_(s.horizontal_reversed ? -robot_config::odometry::horizontal_port
                                                : robot_config::odometry::horizontal_port),
      vertical_wheel_(&vertical_rotation_, robot_config::odometry::vertical_diameter_in,
                      s.vertical_offset_in, robot_config::odometry::tracker_ratio),
      horizontal_wheel_(&horizontal_rotation_, robot_config::odometry::horizontal_diameter_in,
                        s.horizontal_offset_in, robot_config::odometry::tracker_ratio),
      drivetrain_(&left_motors_, &right_motors_, s.track_width_in,
                  robot_config::drive::wheel_diameter_in, robot_config::drive::wheel_rpm,
                  s.horizontal_drift),
      sensors_(&vertical_wheel_, nullptr, &horizontal_wheel_, nullptr, &imu_),
      lateral_settings_(native_settings(s.lateral)),
      angular_settings_(native_settings(s.angular)),
      chassis_(drivetrain_, lateral_settings_, angular_settings_, sensors_) {}

static_assert(!std::is_default_constructible_v<NativeChassisConfiguration>);
static_assert(!std::is_copy_constructible_v<NativeChassisConfiguration>);
const char* phase_status() { return "PHASE 2A: OUTPUTS DISABLED"; }
} // namespace robot

