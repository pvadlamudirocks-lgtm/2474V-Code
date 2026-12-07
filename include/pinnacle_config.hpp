#pragma once
#include "pinnacle_offline.hpp"
#include "robot_geometry.hpp"
namespace robot::pinnacle::config {
#ifndef VALKYRIE_AUTON_COMMAND_INTERFACE
#define VALKYRIE_AUTON_COMMAND_INTERFACE 2
#endif
inline constexpr bool calibration_only=VALKYRIE_AUTON_COMMAND_INTERFACE==9;
// Calibration only changes the passive recorder. Never the driver mapping.
#ifndef VALKYRIE_PINNACLE_CALIBRATION_MODE
#define VALKYRIE_PINNACLE_CALIBRATION_MODE 0
#endif
inline constexpr Mode calibration_mode=static_cast<Mode>(VALKYRIE_PINNACLE_CALIBRATION_MODE);
static_assert(VALKYRIE_PINNACLE_CALIBRATION_MODE>=0&&VALKYRIE_PINNACLE_CALIBRATION_MODE<=16);
inline constexpr unsigned sample_ms=200;
inline constexpr double same_heading_deg=2.0,lateral_residual_in=.5;
// Stationary capture threshold is diagnostic, not a physical qualification.
inline constexpr double stationary_rpm=5;
inline constexpr unsigned stationary_ms=200;
inline constexpr double measured_sensor_distance_mm=unknown;
inline constexpr int calibration_sensor_index=0; // 0 left, 1 front, 2 right
static_assert(calibration_sensor_index>=0&&calibration_sensor_index<3);
inline constexpr std::array<int,3> distance_ports{8,9,10}; // LEFT, FRONT, RIGHT
constexpr bool uniquePorts(){
 constexpr int occupied[]{2,3,4,5,6,7,11,12,13,14,15,16,17,18,19,20};
 for(unsigned i=0;i<distance_ports.size();++i){
  if(distance_ports[i]<1||distance_ports[i]>21)return false;
  for(int p:occupied)if(p==distance_ports[i])return false;
  for(unsigned j=0;j<i;++j)if(distance_ports[i]==distance_ports[j])return false;
 }return true;
}
static_assert(uniquePorts(),"Distance port collision with active or reserved device");
// December 6 surveyed mounting, expressed relative to geometric C.
// Legacy odometry's physical reference is not newly qualified as C.
// All corrections remain disabled; P10 awaits the new survey and P9 is absent.
inline constexpr std::array<SensorGeometry,3> geometry{{
    // P8 - Left, height 10.50 inches
    {
        .calibrated = false,
        .lift_mounted = false,
        .x = robot::geometry::toCenter(robot::geometry::left_sensor.position_r).x,
        .y = robot::geometry::toCenter(robot::geometry::left_sensor.position_r).y,
        .yaw = robot::geometry::left_sensor.yaw
    },

    // P9 - Front, not installed
    {},

    // P10 - pending new measurement. No invented replacement coordinates.
    {}
}};
// Front: collection, preload score, stack score. Each is independently measured.
inline constexpr std::array<SensorGeometry,3> front_geometry{};
inline constexpr bool native_review_approved=false; // independent of old routes
inline constexpr NativeAuthorization authorization=NativeAuthorization::diagnostic;
inline constexpr bool field_autonomous_qualified=false;
// Separate qualification chain for a one-score route; no loader/sensor dependency.
inline constexpr bool preload_competition_qualified=false;
inline constexpr bool preload_review_approved=false;
inline constexpr bool select_preload_fallback=false;
inline constexpr Plan preload_plan{};
inline constexpr bool apply_distance_corrections=false;
// Shadow proposals require an explicit surveyed wall and measured filtering
// limits. No field coordinate or sensor threshold is supplied here.
inline constexpr bool shadow_localization_enabled=false;
inline constexpr std::array<Wall,3> shadow_walls{};
// Future rules-approved external clearance signal; no default timer or controller fallback.
inline constexpr bool field_clearance_qualified=false;
using ClearanceSignal=bool (*)(unsigned stage_started,unsigned now);
inline constexpr ClearanceSignal field_clearance_signal=nullptr;
// Only after a supervised loader-clear communication procedure is qualified.
// Fresh R2 release then press during the handoff confirms HUMAN-observed clearance.
inline constexpr bool loader_confirmation_enabled=false;
inline constexpr Pose provisional_start{61.565f,-60.935f,0}; // NOT a deployment frame
// Set measured Plan fields here (scoring gaps/angles, clearance distances,
// collection/retreat angles, tolerances, and optional cycle budget).
// Author stages and their measured claw dwell / lift timeouts in src/autons.cpp.
// No route qualification or motion authorization is implied by entering measurements.
inline constexpr Plan plan{};
// Match and Skills selections are explicit. Actual competition status alone does not distinguish Skills.
enum class OverrideRoute {legacy,auto1,auto2,skills};
inline constexpr OverrideRoute override_route=OverrideRoute::legacy;
inline constexpr bool skills_native_review_approved=false;
inline constexpr bool skills_field_qualified=false;
}

