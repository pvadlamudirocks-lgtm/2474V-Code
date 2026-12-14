#pragma once
namespace robot::commissioning {
// Persistent task is the sole actuator owner. Competition callbacks signal only.
void start_runtime();
bool request_autonomous();
void revoke_autonomous();
}
