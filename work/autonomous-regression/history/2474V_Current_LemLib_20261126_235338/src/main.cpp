#include "main.h"
#include "commissioning_runtime.hpp"

// The persistent runtime is the sole owner. PROS can end/restart competition
// callbacks without destroying the owner or resetting the lift reference.
void initialize() { robot::commissioning::start_runtime(); }
void disabled() {}
void competition_initialize() {}
void autonomous() {} // deliberately no autonomous route or native writer
void opcontrol() {
    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        pros::delay(20);
    }
}
