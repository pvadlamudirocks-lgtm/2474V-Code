#pragma once
#include "mechanisms.hpp"
#include "pinnacle_v8_route.hpp"
#include "commissioning_drive_policy.hpp"
namespace robot {
void initialize_robot();
void run_lift_timing_test();
void run_stationary_preload_test(double clearance_deg,double score_deg);
void run_school_preload(const PinnacleRoute& route,double score_deg);
void run_pinnacle(const PinnacleRoute& route);
void disable_robot();
// Explicitly aligned, isolated diagnostic origin only; ordinary routes cannot re-anchor invalid pose.
bool begin_autonomous(bool low_power,bool diagnostic_origin=false);
// Called once by the competition service for a new autonomous request.
bool prepare_new_autonomous_period();
void finish_autonomous();
bool autonomous_allowed();
bool begin_driver();
void run_driver();
bool driver_output(commissioning::DriveOutput output,bool coast);
bool sensors_healthy();
bool driver_mechanisms_available();
bool driver_feedback_available();
bool recover_driver_output();
bool driver_health_recovery_pending();
bool driver_recovery_pending();
// Standalone mechanism service: never grants drivetrain ownership.
bool stationary_mechanism_tick(mechanisms::DriverInput input,bool allowed,bool neutral);
bool health_recovery_neutral();
void driver_heartbeat();
bool driver_telemetry_paused();
bool resume_driver_telemetry(bool neutral);
bool driver_mechanisms(mechanisms::DriverInput input,bool allowed,bool neutral);
// Quarantine mechanism control, confirming zero writes before continuing drive.
bool quarantine_driver_mechanisms();
bool retry_driver_mechanisms();
bool driver_isolated_toggle(mechanisms::DriverInput input,bool allowed);
// Serialized, nonblocking autonomous mechanism interfaces. Physical qualification
// is separate from startup homing. Persistent P16 reference is never reset here.
bool lift_to(double degrees,unsigned timeout_ms,mechanisms::Finish finish=mechanisms::Finish::stop);
bool claw(bool open);
bool toggle_for(unsigned duration_ms);
void stop_mechanisms();
int native_command(bool right);
const char* stop_reason();
}
