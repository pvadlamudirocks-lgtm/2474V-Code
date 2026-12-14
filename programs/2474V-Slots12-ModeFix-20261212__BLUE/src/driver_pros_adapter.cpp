#include "driver_pros_adapter.hpp"
#include "robot_config.hpp"
#include "pros/rtos.hpp"
#include <cerrno>
#include <cmath>

namespace robot::driver {
namespace {
Units convert_units(pros::MotorUnits u) {
    switch (u) {
        case pros::MotorUnits::counts: return Units::counts;
        case pros::MotorUnits::rotations: return Units::rotations;
        case pros::MotorUnits::degrees: return Units::degrees;
        default: return Units::unknown;
    }
}
bool read_encoder(const pros::MotorGroup& g, Encoder& e) {
    errno = 0;
    const auto before = g.get_encoder_units(0);
    if (errno || convert_units(before) == Units::unknown) return false;
    errno = 0;
    const double position = g.get_position(0); // signed by native handle, do not reverse again
    if (errno || !std::isfinite(position)) return false;
    errno = 0;
    const auto after = g.get_encoder_units(0);
    if (errno || before != after) return false;
    errno = 0;
    const auto gear = g.get_gearing(0);
    if (errno || gear != pros::MotorGears::blue) return false;
    e = {position, convert_units(before), true};
    return legacy_inches(e).has_value();
}
bool allowed(Mode m) { return !m.disabled && !m.autonomous && m.uptime_ms >= startup_inhibit_ms; }
} // namespace
Mode ProsHardware::mode() {
    return {
    pros::competition::is_disabled() != 0,
    pros::competition::is_autonomous() != 0,
    pros::millis()
};
}
bool ProsHardware::groups_valid() const {
    if (left_.size() != static_cast<int>(robot_config::drive::left_ports.size()) ||
        right_.size() != static_cast<int>(robot_config::drive::right_ports.size())) return false;
    // Gear and signed port checks for EVERY motor, not only the feedback motors.
    for (std::uint8_t i = 0; i < robot_config::drive::left_ports.size(); ++i) {
        errno = 0;
        const auto lp = left_.get_port(i);
        if (errno || lp != robot_config::drive::left_ports[i]) return false;
        errno = 0;
        const auto rp = right_.get_port(i);
        if (errno || rp != robot_config::drive::right_ports[i]) return false;
        errno = 0;
        const auto lg = left_.get_gearing(i);
        if (errno || lg != pros::MotorGears::blue) return false;
        errno = 0;
        const auto rg = right_.get_gearing(i);
        if (errno || rg != pros::MotorGears::blue) return false;
    }
    return true;
}
std::optional<Input> ProsHardware::read_input() {
    errno = 0;
    if (controller_.is_connected() != 1 || errno) return std::nullopt;
    errno = 0;
    const int y = controller_.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    if (errno || y < -127 || y > 127) return std::nullopt;
    errno = 0;
    const int x = controller_.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    if (errno || x < -127 || x > 127) return std::nullopt;
    errno = 0;
    const int up = controller_.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP);
    if (errno || (up != 0 && up != 1)) return std::nullopt;
    return Input{y, x, up == 1};
}
Feedback ProsHardware::read_feedback() {
    Feedback f;
    f.epoch = epoch_;
    f.sampled_ms = pros::millis(); // use oldest possible timestamp of this read batch
    f.valid = groups_valid() && read_encoder(left_, f.left) && read_encoder(right_, f.right);
    if (epoch_ != f.epoch || pros::millis() - f.sampled_ms > max_feedback_age_ms) f.valid = false;
    return f;
}
bool ProsHardware::set_brake(Brake b) {
    const auto native = b == Brake::coast ? pros::MotorBrake::coast : pros::MotorBrake::brake;
    if (b == Brake::coast && !allowed(mode())) return false;
    errno = 0;
    const bool l = left_.set_brake_mode_all(native) == 1 && errno == 0;
    errno = 0;
    const bool r = right_.set_brake_mode_all(native) == 1 && errno == 0;
    return l && r;
}
bool ProsHardware::write_mv(Pair v) {
    const auto zero = [&]() {
        errno = 0;
        const bool l = left_.move_voltage(0) == 1 && errno == 0;
        errno = 0;
        const bool r = right_.move_voltage(0) == 1 && errno == 0;
        return l && r;
    };
    if (!v.left && !v.right) return zero();
    if (v.left < -12000 || v.left > 12000 || v.right < -12000 || v.right > 12000 ||
        !allowed(mode()) || !groups_valid()) { zero(); return false; }
    if (!allowed(mode())) { zero(); return false; }
    errno = 0;
    const bool l = left_.move_voltage(v.left) == 1 && errno == 0;
    if (!l || !allowed(mode())) { zero(); return false; }
    errno = 0;
    const bool r = right_.move_voltage(v.right) == 1 && errno == 0;
    if (!r || !allowed(mode())) { zero(); return false; }
    return true;
}
} // namespace robot::driver
