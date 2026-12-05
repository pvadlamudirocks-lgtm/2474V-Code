#pragma once
#include "mechanisms.hpp"
#include "pinnacle_v8_route.hpp"
#include "commissioning_drive_policy.hpp"
namespace robot {
void initialize_robot();
void run_lift_timing_test();
void run_pinnacle(const PinnacleRoute& route);
void disable_robot();
bool begin_autonomous(bool low_power);
void finish_autonomous();
bool autonomous_allowed();
bool begin_driver();
void run_driver();
bool driver_output(commissioning::DriveOutput output,bool coast);
bool sensors_healthy();
void driver_heartbeat();
bool driver_mechanisms(mechanisms::DriverInput input,bool allowed,bool neutral);
// Serialized, nonblocking autonomous mechanism interfaces. Physical qualification
// is separate from startup homing. Persistent P16 reference is never reset here.
bool lift_to(double degrees,unsigned timeout_ms,mechanisms::Finish finish=mechanisms::Finish::stop);
bool claw(bool open);
bool toggle_for(unsigned duration_ms);
void stop_mechanisms();
int native_command(bool right);
const char* stop_reason();
}
