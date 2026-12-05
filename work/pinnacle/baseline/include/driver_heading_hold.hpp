#pragma once
#include "commissioning_drive_policy.hpp"
#include "drive_diagnostics_config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace robot::commissioning {
// Initial commissioning gains only; units are mV/degree and mV/(degree/s).
// No hardware access, no second motor writer, no autonomous authority.
class HeadingHold {
public:
    static constexpr bool enabled = VALKYRIE_HEADING_HOLD != 0; // default preserves Phase 5C4D
    static constexpr bool speed_priority = VALKYRIE_HH_SPEED_PRIORITY != 0;
    static constexpr double kp = speed_priority ? 120.0 : 180.0;
    static constexpr double kd = speed_priority ? 15.0 : 25.0;
    static constexpr int max_correction_mv = speed_priority ? 1000 : 1500;
    static constexpr int engage_joystick = 15;
    static constexpr unsigned turn_release_ms = 120;
    static constexpr unsigned max_sample_gap_ms = 50;
    bool engaged() const { return engaged_; }
    double target() const { return target_; }
    double error() const { return error_; }
    double rate() const { return rate_; }
    int correction() const { return correction_; }
    void reset() { *this = HeadingHold{}; }

    DriveOutput apply(DriveInput in, DriveOutput out, double yaw, std::uint32_t now) {
        if (!enabled || !in.valid || !in.allowed || in.held || !out.active ||
            !std::isfinite(yaw) || in.forward < -127 || in.forward > 127 ||
            in.turn < -127 || in.turn > 127) { reset(); return out; }
        if (std::abs(in.turn) > 5) {
            reset(); turning_ = true; last_turn_ = now; return out;
        }
        if (turning_ && now - last_turn_ < turn_release_ms) return out;
        turning_ = false;
        // Do not alter legacy neutral braking, low-speed alignment, or reversal.
        if (std::abs(in.forward) < engage_joystick || out.left != out.right || !out.left ||
            (out.left > 0) != (in.forward > 0)) { reset(); return out; }
        const int direction = in.forward > 0 ? 1 : -1;
        const auto dt_ms = now - last_ms_;
        if (!engaged_ || direction != direction_ || dt_ms > max_sample_gap_ms) {
            engaged_ = true; direction_ = direction; target_ = previous_ = yaw;
            last_ms_ = now; rate_ = error_ = 0; correction_ = 0; return out;
        }
        if (!dt_ms) return out;
        const double delta = std::remainder(yaw - previous_, 360.0);
        // A discontinuity is not a valid heading-control sample. Reacquire next tick.
        if (!std::isfinite(delta) || std::abs(delta) > 45.0) { reset(); return out; }
        const double dt = dt_ms / 1000.0;
        const double alpha = dt / (0.08 + dt);
        rate_ += alpha * (delta / dt - rate_);
        previous_ = yaw; last_ms_ = now;
        error_ = std::remainder(target_ - yaw, 360.0);
        const int base = out.left;
        int cap = std::min(max_correction_mv, std::abs(base) / 4);
        double proportional_error = error_;
        if constexpr (speed_priority) {
            // Soft P deadband; retain damping even inside it.
            proportional_error = std::copysign(std::max(0.0, std::abs(error_) - 0.5), error_);
            const int magnitude = std::abs(base);
            // 1000 mV until 60% voltage, then taper continuously to 400 mV.
            cap = std::min(cap, 1000 - std::clamp(magnitude - 7200, 0, 4800) * 600 / 4800);
        }
        correction_ = static_cast<int>(std::lround(std::clamp(kp * proportional_error - kd * rate_,
                                                   -static_cast<double>(cap), static_cast<double>(cap))));
        int l = base + correction_, r = base - correction_;
        if constexpr (speed_priority) {
            // Blend common-mode boost from 30% to 50% throttle. Keep low-speed
            // alignment balanced, add at most 500 mV to average voltage, and
            // never exceed available headroom. Same yaw differential in reverse.
            const int magnitude = std::abs(base);
            const int blend = std::clamp(magnitude - 3600, 0, 2400);
            const int headroom = std::max(0, 12000 - magnitude - std::abs(correction_));
            const int boost = std::min(headroom, std::min(500, std::abs(correction_)) * blend / 2400);
            l += direction * boost; r += direction * boost;
        }
        // Preserve the differential at saturation by reducing common-mode magnitude.
        if (std::max(l,r) > 12000) { const int excess = std::max(l,r)-12000; l-=excess; r-=excess; }
        if (std::min(l,r) < -12000) { const int excess = -12000-std::min(l,r); l+=excess; r+=excess; }
        out.left = std::clamp(l, -12000, 12000); out.right = std::clamp(r, -12000, 12000);
        return out;
    }
private:
    bool engaged_=false, turning_=false;
    int direction_=0, correction_=0;
    std::uint32_t last_ms_=0, last_turn_=0;
    double target_=0, previous_=0, rate_=0, error_=0;
};
}
