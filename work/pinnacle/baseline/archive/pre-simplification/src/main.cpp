#include "main.h"
#include "commissioning_runtime.hpp"
#include <cstdio>

// The persistent runtime is the sole owner. PROS can end/restart competition
// callbacks without destroying the owner or resetting the lift reference.
void initialize() { robot::commissioning::start_runtime(); }
void disabled() { robot::commissioning::revoke_autonomous(); }
void competition_initialize() {}
void autonomous() {
    // No motor writes here: the existing persistent owner runs the guarded route.
    std::printf("6E1 AUTON CALLBACK t=%lu disabled=%d auton=%d\n",static_cast<unsigned long>(pros::millis()),static_cast<int>(pros::competition::is_disabled()),static_cast<int>(pros::competition::is_autonomous()));
    const bool accepted=robot::commissioning::request_autonomous();
    std::printf("6E1 AUTON REQUEST accepted=%d\n",static_cast<int>(accepted));
    std::fflush(stdout);
    if (!accepted) return;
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
