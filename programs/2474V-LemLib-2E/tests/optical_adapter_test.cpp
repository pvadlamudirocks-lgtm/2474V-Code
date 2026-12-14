#include "optical_toggle.hpp"
#include "pros/device.h"
#include "pros/optical.h"
#include <cassert>
#include <cstdio>
static int reads=0,led_sets=0,integration_sets=0;static bool present=true,setup_ok=true;
namespace pros::c {extern "C" {
v5_device_e_t get_plugged_type(uint8_t p){assert(p==17);++reads;return present?E_DEVICE_OPTICAL:E_DEVICE_NONE;}
double optical_get_hue(uint8_t p){assert(p==17);++reads;return 5;}
double optical_get_saturation(uint8_t p){assert(p==17);++reads;return .8;}
int32_t optical_get_proximity(uint8_t p){assert(p==17);++reads;return 200;}
int32_t optical_set_led_pwm(uint8_t p,uint8_t){assert(p==17);++led_sets;return setup_ok?1:-1;}
int32_t optical_set_integration_time(uint8_t p,double){assert(p==17);++integration_sets;return setup_ok?1:-1;}
}}
int main(){using namespace robot::toggle_auto;
 for(unsigned t=0;t<1000;t+=10)assert(driverCommand(t,true,true,false)==0);
 assert(reads==0);assert(driverCommand(1000,true,false,false)==0);assert(reads==4);
 for(unsigned t=1001;t<1050;++t)assert(driverCommand(t,true,false,false)==0);assert(reads==4);
 const auto d=diagnostic();assert(d.valid&&d.hue==5&&d.command==0);
 assert(driverCommand(1050,true,true,false)==0);const int previous=reads;
 present=false;assert(driverCommand(1100,true,false,false)==0);assert(!diagnostic().valid);assert(reads==previous+1);
 assert(driverCommand(1200,false,false,false)==0);assert(reads==previous+1);
 // A later plug-in must configure the device, even after earlier absent samples.
 present=true;setup_ok=false;const int sets=led_sets;
 assert(driverCommand(1250,true,false,false)==0);assert(!diagnostic().valid);assert(led_sets==sets+1);
 setup_ok=true;assert(driverCommand(1300,true,false,false)==0);assert(diagnostic().valid);assert(led_sets==sets+2);
 present=false;assert(driverCommand(1350,true,false,false)==0);assert(!diagnostic().valid);
 present=true;assert(driverCommand(1400,true,false,false)==0);assert(diagnostic().valid);assert(led_sets==sets+3&&integration_sets==led_sets);
 std::puts("PASS late connection, reconnect and configuration retry");
 std::puts("PASS Optical API spacing, P17 raw non-actuating diagnostics, absence continuity and zero autonomous sensor calls");
}
