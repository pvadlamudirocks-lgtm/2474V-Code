#pragma once
#include "dashboard_view.hpp"
namespace motion_log {
// A point move does not prescribe final heading, and a swing does not prescribe final XY.
enum class Check { position, heading, pose };
extern bool enabled;
void begin(const char* name,double x,double y,double heading,unsigned timeout_ms,Check check=Check::pose);
void finish();
// Read-only driver recorder snapshot; rendering is handled by the existing screen task.
void publish_driver_sample(double x,double y,double heading,double lift,const char* claw,unsigned elapsed,unsigned waypoint,bool valid);
void publish_dashboard(const char* mode,const char* fault,bool drive,bool mechanism,bool odometry,const char* instruction,unsigned step,unsigned accepted,unsigned optional_ports,double latest_lift,const char* rejection,unsigned session);
void initialize_display();
void publish_recovery(const char* event);
void configure_field(dashboard::Field); // only a surveyed frame may be supplied
}
