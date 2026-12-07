#include "mechanisms_pros_adapter.hpp"
#include "pros/misc.hpp"
#include "pros/device.h"
#include "pros/adi.h"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace robot::mechanisms;
int main(){pros::Motor t{13},l{14},r{15},g{-19};pros::Rotation s;ProsHardware h(t,l,r,s,g);
 assert(h.healthy());assert(h.prepare_lift());assert(t.brake&&l.brake&&r.brake&&!s.reverse);assert(h.reset_lift_position());assert(!h.reset_lift_position());assert(s.resets==1);
 s.raw=40170;assert(std::abs(h.lift_position()-401.7)<1e-9);s.raw=2147483647;assert(std::isnan(h.lift_position()));s.raw=0;
 assert(!h.write_lift({true,200}));assert(t.last==0&&l.last==0&&r.last==0);assert(h.write_claw(false));assert(pros::c::adi_port=='H'&&pros::c::adi_raw==0);assert(!h.write_claw(true));
 pros::competition::disabled=0;assert(h.write_lift({true,200}));assert(t.last==-200&&l.last==200&&r.last==-200&&r.velocity);assert(h.write_lift({true,-180}));assert(t.last==180&&l.last==-180&&r.last==180);
 assert(h.write_lift({false,800}));assert(t.last==-800&&l.last==800&&r.last==-800&&!t.velocity);assert(!h.write_lift({false,12001}));assert(t.last==0&&r.last==0);assert(h.write_toggle(127)&&g.last==-127);assert(h.write_toggle(-127)&&g.last==127);assert(h.write_toggle(0)&&g.last==0);assert(h.write_claw(true)&&pros::c::adi_raw==1);
 pros::c::missing=14;assert(!h.healthy());assert(!h.write_lift({false,800}));assert(t.last==0&&r.last==0);pros::c::missing=0;
 l.fail=true;int z=t.zeros;assert(!h.write_lift({true,200}));assert(t.zeros>z&&t.last==0&&r.last==0);g.fail=true;assert(!h.write_toggle(127)&&g.last==0);
 std::cout<<"mock PROS adapter tests passed\n";
}
