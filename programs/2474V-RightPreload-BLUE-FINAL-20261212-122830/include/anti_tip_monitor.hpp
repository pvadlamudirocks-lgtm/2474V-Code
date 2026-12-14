#pragma once
#include <cmath>
#include <cstdint>
#include <limits>

namespace robot::commissioning {
// Diagnostic only: no motor output, thresholds, axis assumptions, or zeroing.
class AntiTipMonitor {
public:
    static constexpr bool intervention_enabled = false;
    static constexpr std::uint32_t period_ms = 50, max_gap_ms = 200;
    static constexpr double invalid = std::numeric_limits<double>::quiet_NaN();
    struct Sample {
        bool valid=false, rate_valid=false;
        double pitch=invalid, roll=invalid, pitch_rate=invalid, roll_rate=invalid;
        std::uint32_t ms=0;
    };
    bool due(std::uint32_t now) const { return !attempted_ || now-last_attempt_>=period_ms; }
    void update(std::uint32_t now, bool ok, double pitch, double roll) {
        attempted_=true; last_attempt_=now;
        if(!ok || !angle_ok(pitch) || !angle_ok(roll)) { sample_=Sample{}; return; }
        const auto old=sample_;
        sample_={true,false,pitch,roll,invalid,invalid,now};
        const auto dt=now-old.ms;
        if(!old.valid || dt<period_ms || dt>max_gap_ms) return;
        const double seconds=dt/1000.0;
        const double p=std::remainder(pitch-old.pitch,360.0)/seconds;
        const double r=std::remainder(roll-old.roll,360.0)/seconds;
        const double alpha=seconds/(0.10+seconds);
        sample_.pitch_rate=old.rate_valid?old.pitch_rate+alpha*(p-old.pitch_rate):p;
        sample_.roll_rate=old.rate_valid?old.roll_rate+alpha*(r-old.roll_rate):r;
        sample_.rate_valid=true;
    }
    Sample snapshot(std::uint32_t now) const {
        if(!sample_.valid || now-sample_.ms>max_gap_ms) return {};
        return sample_;
    }
private:
    static bool angle_ok(double angle) { return std::isfinite(angle) && std::abs(angle)<=180.0; }
    bool attempted_=false;
    std::uint32_t last_attempt_=0;
    Sample sample_{};
};
}
