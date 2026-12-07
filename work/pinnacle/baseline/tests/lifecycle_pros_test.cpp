#include "lifecycle_pros.hpp"
#include "pros/rtos.hpp"
#include "pros/adi.h"
#include <cassert>
#include <iostream>
namespace l=robot::lifecycle;
int main(){
    pros::Controller controller;
    l::ProsButtons buttons(controller);
    controller.buttons[pros::E_CONTROLLER_DIGITAL_L1]=1;
    controller.edges[pros::E_CONTROLLER_DIGITAL_R1]=1;
    auto sample=buttons.read();assert(sample&&sample->l1&&sample->r1_edge&&!sample->l2);
    sample=buttons.read();assert(sample&&!sample->r1_edge);
    controller.buttons[pros::E_CONTROLLER_DIGITAL_X]=2;assert(!buttons.read());
    controller.buttons[pros::E_CONTROLLER_DIGITAL_X]=0;controller.fail=true;assert(!buttons.read());
    controller.fail=false;controller.connected=0;assert(!buttons.read());controller.connected=1;
    pros::MotorGroup left({-6,4}),right({-3,2});
    pros::Motor top{13},middle{14},lower{15},toggle{-19};pros::Rotation sensor;
    std::uint32_t epoch=1;
    l::ProsDriverOnlyRuntime runtime(left,right,controller,epoch,top,middle,lower,sensor,toggle);
    constexpr l::Qualification q{true,true,true,{true,true,true,true,true}};
    assert(!runtime.initialize({}));assert(left.writes.empty()&&sensor.resets==0);
    assert(runtime.initialize(q));assert(sensor.resets==1&&pros::c::adi_raw==0);
    pros::competition::disabled=0;pros::clock_ms=3500;assert(runtime.tick());
    controller.y=50;controller.x=10;controller.buttons[pros::E_CONTROLLER_DIGITAL_B]=1;controller.edges[pros::E_CONTROLLER_DIGITAL_R1]=1;
    pros::clock_ms+=10;assert(runtime.tick());
    assert(left.writes.back()==robot::driver::command_to_mv(63)&&right.writes.back()==robot::driver::command_to_mv(37));
    assert(top.last==-200&&middle.last==200&&lower.last==-200&&toggle.last==-127&&pros::c::adi_raw==1);
    pros::competition::autonomous=1;pros::clock_ms+=10;assert(runtime.tick());
    assert(left.writes.back()==0&&right.writes.back()==0&&top.last==0&&middle.last==0&&lower.last==0&&toggle.last==0&&sensor.resets==1&&pros::c::adi_raw==1);
    assert(runtime.halt());assert(!runtime.tick());
    std::cout<<"PASS: PROS composition and button validation (mock hardware)\n";
}
