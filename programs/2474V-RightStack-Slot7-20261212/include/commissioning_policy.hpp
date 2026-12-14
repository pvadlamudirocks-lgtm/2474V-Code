#pragma once
#include <cstdint>

namespace robot::commissioning {
// Hard inhibit in this release. Driver-only qualification is separate from
// geometry/PID/navigation qualification. A reviewed change is required to arm.
struct Approval {
    bool driver_release=false, drive_mapping=false, encoder_scale=false;
    bool lift_limits=false, lift_feedback=false, claw_polarity=false, toggle_direction=false;
    bool complete() const {
        return driver_release && drive_mapping && encoder_scale && lift_limits &&
               lift_feedback && claw_polarity && toggle_direction;
    }
};
inline constexpr Approval approval{};
static_assert(!approval.driver_release, "Phase 2D.2B1 is passive only");

struct BootInput {
    bool disabled=false, autonomous=false, connected=false, healthy=false;
    bool neutral=false, a=false, y=false;
    std::uint32_t now=0;
};
// Future supervised driver-only boot confirmation. This is a human declaration
// that the lift is physically at home, NOT a sensor measurement of home.
// Require fresh release of both buttons, then continuous A+Y for 2 s while
// disabled and healthy. A new confirmation is required on each program boot.
class HomeConfirmation {
public:
    bool update(Approval permit, BootInput in) {
        if (used_) return false;
        if (!permit.complete() || !in.disabled || in.autonomous || !in.connected ||
            !in.healthy || !in.neutral) { released_=holding_=false; return false; }
        if (!in.a && !in.y) { released_=true; holding_=false; return false; }
        if (!in.a || !in.y) { holding_=false; return false; }
        if (!released_) return false;
        if (!holding_ || in.now-last_>100u) { began_=in.now; holding_=true; }
        last_=in.now;
        if (in.now-began_<2000u) return false;
        used_=true; return true;
    }
private:
    bool released_=false, holding_=false, used_=false;
    std::uint32_t began_=0,last_=0;
};
} // namespace robot::commissioning
