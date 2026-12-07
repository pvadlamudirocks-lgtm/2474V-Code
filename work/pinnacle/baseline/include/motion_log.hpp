#pragma once
namespace motion_log {
// A point move does not prescribe final heading, and a swing does not prescribe final XY.
enum class Check { position, heading, pose };
extern bool enabled;
void begin(const char* name,double x,double y,double heading,unsigned timeout_ms,Check check=Check::pose);
void finish();
// Read-only driver recorder snapshot; rendering is handled by the existing screen task.
void publish_driver_sample(double x,double y,double heading,double lift,const char* claw,unsigned elapsed,unsigned waypoint,bool valid);
}
