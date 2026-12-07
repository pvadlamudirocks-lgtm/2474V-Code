#include "driver_control.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robot::driver {
namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double nominal_counts_per_motor_rev = 300.0;
constexpr double ticks_per_inch = (300.0 * (600.0 / 450.0)) / (2.75 * pi);
constexpr double brake_kp = 2.0; // Vedant driver baseline; autonomous PID is separate
int deadzone(int value) { return value >= -5 && value <= 5 ? 0 : value; }
int clamp_command(double value) { // callers establish finite input
    return static_cast<int>(std::clamp(value, -127.0, 127.0));
}
bool drive_mode(Mode m) { return !m.disabled && !m.autonomous && m.uptime_ms >= startup_inhibit_ms; }
} // namespace

std::optional<Pair> arcade_mix(int y, int x) {
    if (y < -127 || y > 127 || x < -127 || x > 127) return std::nullopt;
    const int f = deadzone(y);
    const int t = clamp_command(1.30 * deadzone(x));
    return Pair{clamp_command(f + t), clamp_command(f - t)};
}
int command_to_mv(int command) {
    return static_cast<int>(std::clamp(command, -127, 127) * (12000.0 / 127.0));
}
std::optional<double> legacy_inches(Encoder e) {
    if (!e.blue || !std::isfinite(e.position)) return std::nullopt;
    double counts;
    switch (e.units) {
        case Units::counts: counts = e.position; break;
        case Units::rotations: counts = e.position * nominal_counts_per_motor_rev; break;
        case Units::degrees: counts = (e.position / 360.0) * nominal_counts_per_motor_rev; break;
        default: return std::nullopt;
    }
    // Reject PROS_ERR integer sentinel and impossible/unsafe legacy int conversions.
    constexpr double hi = static_cast<double>(std::numeric_limits<std::int32_t>::max());
    constexpr double lo = static_cast<double>(std::numeric_limits<std::int32_t>::min());
    if (!std::isfinite(counts) || counts >= hi || counts < lo || e.position == hi) return std::nullopt;
    return static_cast<std::int32_t>(counts) / ticks_per_inch;
}
std::optional<Position> normalize(Feedback f, std::uint32_t now) {
    if (!f.valid || now - f.sampled_ms > max_feedback_age_ms) return std::nullopt;
    auto l = legacy_inches(f.left), r = legacy_inches(f.right);
    if (!l || !r) return std::nullopt;
    return Position{*l, *r};
}
Ticket Ownership::request_quiescence() {
    if (state_ == State::driver || state_ == State::faulted) return 0;
    // Never recycle a ticket on overflow; permanent blocked state at exhaustion.
    if (generation_ == std::numeric_limits<Ticket>::max()) { state_ = State::blocked; return 0; }
    ++generation_; state_ = State::waiting; return generation_;
}
bool Ownership::acknowledge_quiescence(Ticket t) {
    if (!t || t != generation_ || state_ != State::waiting) return false;
    state_ = State::ready; return true;
}
bool Ownership::grant_driver(Ticket t, Mode mode) {
    if (!t || t != generation_ || state_ != State::ready || !drive_mode(mode)) return false;
    state_ = State::driver; return true;
}
bool Ownership::release_driver(Ticket t, bool clean_stop) {
    if (!owns(t)) return false;
    state_ = clean_stop ? State::blocked : State::faulted;
    return true;
}
bool Ownership::owns(Ticket t) const { return t && t == generation_ && state_ == State::driver; }
bool Ownership::permits(Ticket t, Mode mode) const { return owns(t) && drive_mode(mode); }

bool Control::fail(Fault f) { if (fault_ == Fault::none) fault_ = f; active_ = false; return false; }
bool Control::begin(Feedback sample, std::uint32_t now, bool qualified) {
    // Faults persist for this control instance; later lifecycle must explicitly review/reconstruct.
    if (fault_ != Fault::none || active_) return false;
    if (!qualified) return fail(Fault::not_qualified);
    const auto p = normalize(sample, now);
    if (!p) return fail(Fault::feedback);
    targets_ = *p; epoch_ = sample.epoch; left_units_ = sample.left.units;
    right_units_ = sample.right.units; coast_ = false; active_ = true; return true;
}
std::optional<Pair> Control::step(Input input, Feedback sample, std::uint32_t now) {
    if (!active_ || fault_ != Fault::none) return std::nullopt;
    const auto mixed = arcade_mix(input.y, input.x);
    if (!mixed) { fail(Fault::input); return std::nullopt; }
    const auto p = normalize(sample, now);
    if (!p) { fail(Fault::feedback); return std::nullopt; }
    if (epoch_ != sample.epoch || left_units_ != sample.left.units || right_units_ != sample.right.units) {
        fail(Fault::epoch_changed); return std::nullopt;
    }
    if (input.up_edge && !coast_) { coast_ = true; targets_ = *p; }
    if (coast_) return mixed;
    if (mixed->left != 0 || mixed->right != 0) { targets_ = *p; return mixed; }
    const double l = brake_kp * (targets_.left - p->left);
    const double r = brake_kp * (targets_.right - p->right);
    if (!std::isfinite(l) || !std::isfinite(r)) { fail(Fault::feedback); return std::nullopt; }
    return Pair{clamp_command(l), clamp_command(r)};
}
bool Session::fail(Fault f, Ticket lease) {
    if (fault_ == Fault::none) fault_ = f;
    if (owner_.owns(lease)) {
        // Even if one side failed, make a fresh best-effort zero attempt and restore BRAKE.
        const bool zero_ok = hw_.write_mv({0,0});
        const bool brake_ok = hw_.set_brake(Brake::brake);
        if (!zero_ok || !brake_ok) fault_ = Fault::hardware;
        owner_.release_driver(lease, false); // faulted; no automatic recovery or acknowledgement
    }
    active_ = false; control_.end(); return false;
}
bool Session::begin(Ticket lease, bool qualified) {
    if (fault_ != Fault::none || active_ || !owner_.owns(lease)) return false;
    if (!owner_.permits(lease, hw_.mode())) return fail(Fault::mode, lease);
    if (!qualified) return fail(Fault::not_qualified, lease);
    if (!hw_.write_mv({0,0}) || !hw_.set_brake(Brake::brake)) return fail(Fault::hardware, lease);
    const Feedback f = hw_.read_feedback();
    if (!control_.begin(f, hw_.mode().uptime_ms, qualified)) return fail(control_.fault(), lease);
    if (!owner_.permits(lease, hw_.mode())) return fail(Fault::mode, lease);
    lease_ = lease; active_ = true; return true;
}
bool Session::tick(Ticket lease) {
    // A stale ticket is rejected without touching the live owner's motors or state.
    if (!active_ || lease != lease_ || !owner_.owns(lease)) return false;
    if (!owner_.permits(lease, hw_.mode())) return fail(Fault::mode, lease);
    auto input = hw_.read_input();
    if (!input) return fail(Fault::input, lease);
    auto sample = hw_.read_feedback();
    const Brake before = control_.brake();
    auto cmd = control_.step(*input, sample, hw_.mode().uptime_ms);
    if (!cmd) return fail(control_.fault(), lease);
    if (!owner_.permits(lease, hw_.mode())) return fail(Fault::mode, lease);
    if (control_.brake() != before && !hw_.set_brake(control_.brake())) return fail(Fault::hardware, lease);
    if (!owner_.permits(lease, hw_.mode())) return fail(Fault::mode, lease);
    if (!hw_.write_mv({command_to_mv(cmd->left), command_to_mv(cmd->right)})) return fail(Fault::hardware, lease);
    return true;
}
bool Session::stop(Ticket lease) {
    if (!active_ || lease != lease_ || !owner_.owns(lease)) return false;
    const bool zero_ok = hw_.write_mv({0,0});
    const bool brake_ok = hw_.set_brake(Brake::brake);
    active_ = false; control_.end(); owner_.release_driver(lease, zero_ok && brake_ok);
    if (!zero_ok || !brake_ok) { fault_ = Fault::hardware; return false; }
    return true;
}
} // namespace robot::driver
