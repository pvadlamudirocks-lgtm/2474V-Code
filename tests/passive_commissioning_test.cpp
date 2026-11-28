#include "commissioning_runtime.hpp"
#include "lifecycle_pros.hpp"
#include "pros/device.h"
#include "pros/motors.h"
#include "pros/rotation.h"
#include "pros/imu.h"
#include "pros/screen.hpp"
#include "pros/rtos.hpp"
#include "pros/adi.h"
#include <cassert>
#include <iostream>
void initialize();void disabled();void autonomous();void competition_initialize();
void one_cycle(){pros::delays=0;try{pros::task_fn(pros::task_arg);}catch(const pros::StopMockLoop&){} }
int main(){
    initialize();initialize();assert(pros::task_creations==1&&pros::task_fn);
    assert(!pros::controller_constructions&&!pros::group_constructions&&!pros::motor_constructions&&!pros::rotation_constructions);
    one_cycle();assert(pros::c::rotation_reads==3&&pros::c::imu_reads==1&&pros::screen::prints==6&&pros::c::motor_reads==4);
    pros::competition::disabled=0;pros::competition::autonomous=1;autonomous();one_cycle();
    pros::competition::autonomous=0;pros::c::missing=7;one_cycle();assert(pros::c::rotation_reads==8);
    disabled();competition_initialize();assert(pros::task_creations==1);
    assert(!pros::controller_constructions&&!pros::group_constructions&&!pros::motor_constructions&&!pros::rotation_constructions&&pros::c::adi_raw==-1);
    std::cout<<"PASS: actual passive runtime entry, repeated init, mode changes, missing tracker, no hardware constructors or ADI writes (mock PROS)\n";
}
