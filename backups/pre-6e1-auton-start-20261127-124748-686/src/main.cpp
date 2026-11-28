#include "main.h"
#include "commissioning_runtime.hpp"

// The persistent runtime is the sole owner. PROS can end/restart competition
// callbacks without destroying the owner or resetting the lift reference.
void initialize() { robot::commissioning::start_runtime(); }
void disabled() { robot::commissioning::revoke_autonomous(); }
void competition_initialize() {}
void autonomous() {
    // No motor writes here: the existing persistent owner runs the guarded route.
    if (!robot::commissioning::request_autonomous()) return;
    while (!pros::competition::is_disabled() && pros::competition::is_autonomous()) {
        pros::delay(20);
    }
    robot::commissioning::revoke_autonomous();
}
void opcontrol() {
    robot::commissioning::revoke_autonomous();
    while (!pros::competition::is_disabled() && !pros::competition::is_autonomous()) {
        pros::delay(20);
    }
}
