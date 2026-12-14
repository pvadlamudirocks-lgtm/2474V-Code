// Include actual commissioning implementation, substituting only PROS/LemLib APIs.
#include "../src/commissioning_runtime.cpp"
#include <cassert>
#include <iostream>
int main(){
 using namespace robot::commissioning;
 Runtime rt;rt.initialized=true;
 rt.left.set_encoder_units_all(pros::MotorUnits::rotations);rt.right.set_encoder_units_all(pros::MotorUnits::rotations);
 pros::c::status=static_cast<pros::imu_status_e_t>(18);
 assert(rt.healthy());assert(rt.gate.arm(pros::millis()));
 pros::competition::disabled=0;pros::competition::autonomous=0;
 rt.tick();assert(rt.left.writes.back()==0&&rt.right.writes.back()==0);
 rt.controller.buttons[pros::E_CONTROLLER_DIGITAL_A]=1;rt.tick();
 rt.controller.y=127;rt.tick();assert(rt.left.writes.back()==2500&&rt.right.writes.back()==2500);
 rt.controller.buttons[pros::E_CONTROLLER_DIGITAL_A]=0;rt.tick();assert(rt.left.writes.back()==0&&rt.right.writes.back()==0);
 rt.controller.y=0;rt.tick();rt.controller.buttons[pros::E_CONTROLLER_DIGITAL_A]=1;rt.tick();rt.controller.y=127;rt.tick();
 pros::competition::autonomous=1;rt.tick();assert(rt.left.writes.back()==0&&rt.right.writes.back()==0);
 pros::competition::autonomous=0;rt.controller.y=0;rt.controller.buttons[pros::E_CONTROLLER_DIGITAL_A]=0;rt.tick();rt.controller.buttons[pros::E_CONTROLLER_DIGITAL_A]=1;rt.tick();
 rt.controller.y=127;rt.left.disable_after_write=true;rt.tick();assert(rt.gate.fault()!=robot::integration::OutputInterlock::Fault::none);assert(rt.left.writes.back()==0&&rt.right.writes.back()==0);
 pros::competition::disabled=0;rt.left.disable_after_write=false;rt.tick();assert(rt.left.writes.back()==0&&rt.right.writes.back()==0);
 std::cout<<"PASS: actual runtime tick with mock devices; deadman, mode lock, between-write disable and latched stop\n";
}
