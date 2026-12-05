#include "autons.hpp"
#include "commissioning_6c.hpp"
#include "native_motion_lemlib.hpp"
namespace robot::autons {
// Single approved test. Target (0,24), timeout 4000 ms, maxSpeed 30.
// Preset remains the shared source of truth for the guard and the movement.
navigation::Command qualification_command(){return commissioning::phase6c::preset(1);}
void run_qualification(lemlib::Chassis& chassis,const navigation::Command& c){
    // Synchronous: native guard must stay bound until confirmed stop/return.
    chassis.moveToPoint(c.x,c.y,c.timeout_ms,navigation::point_params(c),false);
}
}
