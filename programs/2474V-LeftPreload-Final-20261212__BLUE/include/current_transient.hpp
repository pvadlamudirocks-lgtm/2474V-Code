#pragma once
#include <cstdint>
#include <cmath>
namespace robot::motor_health {
// Application-level load/stall evidence only. Native smart-motor current and
// thermal regulation are unchanged. A reversal may have zero RPM and high
// current for one sample: it is not a reason to revoke ownership.
struct CurrentTransient {
    static constexpr int limit_ma=2500;
    static constexpr double stalled_rpm=5.0;
    static constexpr std::uint32_t duration_ms=300, max_gap_ms=150;
    bool tracking=false;
    std::uint32_t first=0,last=0;
    bool stop(int ma,bool current_valid,double rpm,bool rpm_valid,std::uint32_t now){
        if(!current_valid||!rpm_valid||!std::isfinite(rpm)||ma<=limit_ma||std::abs(rpm)>stalled_rpm){tracking=false;return false;}
        if(!tracking||now-last>max_gap_ms){tracking=true;first=now;}
        last=now;
        return now-first>=duration_ms;
    }
};
}
