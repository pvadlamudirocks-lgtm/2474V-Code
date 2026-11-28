#pragma once
namespace motion_log {
extern bool enabled;
void begin(const char* name,double x,double y,double heading,unsigned timeout_ms);
void finish();
}
