#pragma once
#include "native_motion.hpp"
namespace lemlib { class Chassis; }
namespace robot::autons {
// Called only by the persistent commissioning owner with an active native guard.
navigation::Command qualification_command();
void run_qualification(lemlib::Chassis& chassis,const navigation::Command& command);
}
