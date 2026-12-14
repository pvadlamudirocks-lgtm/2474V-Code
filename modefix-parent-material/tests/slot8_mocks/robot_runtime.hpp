#pragma once
namespace robot {
void initialize_robot();bool prepare_new_autonomous_period();const char* stop_reason();
void run_driver();void disable_robot();bool sensors_healthy();
}
