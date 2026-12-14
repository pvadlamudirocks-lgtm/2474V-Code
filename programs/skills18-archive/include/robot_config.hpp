#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include "pros/abstract_motor.hpp"
#include "robot_geometry.hpp"

// Source settings, not physical certification. See docs/HARDWARE_CONFIGURATION.md.
namespace robot_config {
// The old Phase 2A chassis remains inaccessible; separate commissioning owns drive.
inline constexpr bool phase_2a_non_actuating = true;
inline constexpr bool navigation_enabled = false;
static_assert(phase_2a_non_actuating && !navigation_enabled,
              "Phase 2A must remain non-actuating; enabling requires later review");
namespace drive {
inline constexpr std::array<std::int8_t, 2> left_ports{-6, 4};
inline constexpr std::array<std::int8_t, 2> right_ports{-3, 2};
inline constexpr auto cartridge = pros::v5::MotorGears::blue;
inline constexpr float cartridge_rpm = 600.0F;
inline constexpr float wheel_rpm = robot::geometry::drive_wheel_rpm;
inline constexpr float external_motor_to_wheel_ratio = cartridge_rpm / wheel_rpm;
inline constexpr float wheel_diameter_in = robot::geometry::drive_diameter;
// Measured geometric track width; effective turning geometry remains unqualified.
inline constexpr std::optional<float> track_width_in = robot::geometry::track_width;
inline constexpr std::optional<float> horizontal_drift = std::nullopt; // Needs tuning.
}
namespace odometry {
inline constexpr std::int8_t vertical_port = 7;
inline constexpr std::int8_t horizontal_port = 5;
inline constexpr std::int8_t imu_port = 20;
inline constexpr float vertical_diameter_in = robot::geometry::vertical.effective_diameter;
inline constexpr float horizontal_diameter_in = robot::geometry::horizontal.effective_diameter;
inline constexpr float tracker_ratio = 1.0F;
// Audit evidence only, NOT qualified LemLib geometry.
inline constexpr float source_vertical_offset_magnitude_in = 0.125F;
inline constexpr float source_horizontal_offset_magnitude_in = 2.000F;
inline constexpr bool source_vertical_reversed = false;
inline constexpr bool source_horizontal_reversed = false;
// Same selection as the live chassis; older +.500/+1.375 values are history only.
inline constexpr std::optional<float> vertical_offset_in = robot::geometry::selected_offsets.vertical;
inline constexpr std::optional<float> horizontal_offset_in = robot::geometry::selected_offsets.horizontal;
// LemLib requires forward-positive vertical and LEFT-positive horizontal travel.
inline constexpr std::optional<bool> vertical_reversed = false;
inline constexpr std::optional<bool> horizontal_reversed = false;
}
// Registry only. No mechanism device objects are instantiated.
namespace mechanisms {
struct MotorSpec {
    std::int8_t port;
    pros::v5::MotorGears cartridge;
    bool native_reversed;
    int command_sign; // Apply once, separately from native reversal.
};
inline constexpr MotorSpec lift_top{13, pros::v5::MotorGears::green, false, -1};
inline constexpr MotorSpec lift_left{14, pros::v5::MotorGears::green, false, +1};
inline constexpr MotorSpec lift_right{15, pros::v5::MotorGears::green, false, -1};
inline constexpr std::int8_t lift_rotation_port = 16;
inline constexpr bool lift_rotation_native_reversed = false;
inline constexpr float lift_sensor_sign = +1.0F;
inline constexpr float lift_sensor_degrees_per_mechanism_degree = 1.0F;
inline constexpr float lift_external_ratio = 1.0F;
inline constexpr char claw_adi_port = 'H';
inline constexpr bool source_claw_open_output = true; // Conflicting comment: retest.
inline constexpr MotorSpec toggle{19, pros::v5::MotorGears::green, true, -1};
inline constexpr int toggle_other_port = 0; // Unbound; never instantiate.
inline constexpr bool arm_enabled = false;
inline constexpr MotorSpec arm{0, pros::v5::MotorGears::green, false, +1}; // Unassigned; P17 used by Optical.
inline constexpr int arm_rotation_port = 0;
inline constexpr bool flex_enabled = false;
inline constexpr int flex_left_port = 11;
inline constexpr int flex_right_port = 12;
inline constexpr bool flex_left_reversed = false;
inline constexpr bool flex_right_reversed = true;
// Flex source constructors omit cartridge selection; no cartridge is invented here.
inline constexpr int claw_distance_port = 0;
inline constexpr int lift_height_distance_port = 0;
inline constexpr int localization_distance_port = 0;
inline constexpr bool legacy_pneumatics_enabled = false;
inline constexpr char legacy_claw_flip_adi_port = 'B'; // Wiring unconfirmed.
inline constexpr bool home_switch_enabled = false;
inline constexpr char legacy_home_switch_adi_port = 'C';
inline constexpr int lift_bottom_limit_adi_port = 0;
}
// Lateral error units: inches. Angular error units: degrees. Timeouts: milliseconds.
// Zero defaults are inert placeholders, not tuned or used by a live chassis.
struct ControllerPlan {
    float kP = 0;
    float kI = 0;
    float kD = 0;
    float anti_windup_range = 0;
    float small_error = 0;
    float small_error_timeout_ms = 0;
    float large_error = 0;
    float large_error_timeout_ms = 0;
    float slew = 0; // Native acceleration limiter; tune in later qualification.
};
inline constexpr ControllerPlan lateral_pid{};
inline constexpr ControllerPlan angular_pid{};
inline constexpr bool lateral_pid_tuned = false;
inline constexpr bool angular_pid_tuned = false;

// Reserve future active mechanisms even though no hardware is constructed now.
constexpr bool active_ports_unique() {
    constexpr int ports[]{drive::left_ports[0], drive::left_ports[1],
        drive::right_ports[0], drive::right_ports[1], odometry::vertical_port,
        odometry::horizontal_port, odometry::imu_port, mechanisms::lift_top.port,
        mechanisms::lift_left.port, mechanisms::lift_right.port,
        mechanisms::lift_rotation_port, mechanisms::toggle.port};
    for (unsigned i = 0; i < sizeof(ports) / sizeof(ports[0]); ++i) {
        const int port = ports[i] < 0 ? -ports[i] : ports[i];
        if (port < 1 || port > 21) return false;
        for (unsigned j = 0; j < i; ++j) {
            const int other = ports[j] < 0 ? -ports[j] : ports[j];
            if (port == other) return false;
        }
    }
    return true;
}
static_assert(active_ports_unique(), "Duplicate or invalid reserved Smart Port");
} // namespace robot_config
