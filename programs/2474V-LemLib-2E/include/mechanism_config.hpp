#pragma once
#include <cstdint>
namespace robot::mechanisms::config {
// P16 accumulated degrees, not arm angle. Source values, not new physical certification.
inline constexpr double min_deg=0.0, lower_stop_deg=2.0, max_deg=3000.0;
inline constexpr double intake_deg=38.5, legacy_alliance_1_deg=32.1;
inline constexpr double pinnacle_clearance_deg=401.7, pinnacle_score_deg=140.2;
inline constexpr double kp=80.0, tolerance_deg=2.0;
inline constexpr int up_rpm=200, down_rpm=110, voltage_cap=12000; // legacy autonomous diagnostic units
inline constexpr int up_power=127, down_power=83;
inline constexpr std::uint32_t settle_ms=200, update_gap_ms=100, driver_preset_timeout_ms=2000;
inline constexpr std::uint32_t toggle_pulse_ms=395, toggle_service_ms=5;
inline constexpr int toggle_power=127;
// No automatic hold authorization until qualified, separately for driver preset and auton.
inline constexpr bool driver_preset_hold_validated=false, auton_hold_validated=false;
inline constexpr bool claw_toggle_overlap_validated=false;
}
