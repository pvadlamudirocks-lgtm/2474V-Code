#include "optical_toggle.hpp"
#include "pros/device.h"
#include "pros/optical.h"
#include <cassert>
#include <cstdio>
static int reads=0;static bool present=true;
namespace pros::c {extern "C" {
v5_device_e_t get_plugged_type(uint8_t p){assert(p==18);++reads;return present?E_DEVICE_OPTICAL:E_DEVICE_NONE;}
double optical_get_hue(uint8_t){++reads;return 5;}
double optical_get_saturation(uint8_t){++reads;return .8;}
int32_t optical_get_proximity(uint8_t){++reads;return 200;}
int32_t optical_set_led_pwm(uint8_t,uint8_t){return 1;}
int32_t optical_set_integration_time(uint8_t,double){return 1;}
}}
int main(){using namespace robot::toggle_auto;
 for(unsigned t=0;t<1000;t+=10)assert(driverCommand(t,true,true,false)==0);
 assert(reads==0);assert(driverCommand(1000,true,false,false)==0);assert(reads==4);
 for(unsigned t=1001;t<1050;++t)assert(driverCommand(t,true,false,false)==0);assert(reads==4);
 const auto d=diagnostic();assert(d.valid&&d.hue==5&&d.command==0);
 assert(driverCommand(1050,true,true,false)==0);const int previous=reads;
 present=false;assert(driverCommand(1100,true,false,false)==0);assert(!diagnostic().valid);assert(reads==previous+1);
 assert(driverCommand(1200,false,false,false)==0);assert(reads==previous+1);
 std::puts("PASS Optical API spacing, P18 raw non-actuating diagnostics, absence continuity and zero autonomous sensor calls");
}
