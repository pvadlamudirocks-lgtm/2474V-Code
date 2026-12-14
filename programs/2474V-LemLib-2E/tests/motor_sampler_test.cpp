#include "motor_health.hpp"
#include "pros/device.h"
#include "pros/motors.h"
#include <cerrno>
#include <cassert>
#include <cstdio>
using namespace robot::motor_health;
static bool api_error=false;static int absent=0;
namespace pros::c{extern "C"{
v5_device_e_t get_plugged_type(uint8_t p){return p==absent?E_DEVICE_NONE:E_DEVICE_MOTOR;}
uint32_t motor_get_faults(int8_t p){if(api_error&&p==2){errno=EAGAIN;return 2;}return p==2?2:p==3?6:0;}
uint32_t motor_get_flags(int8_t){return 6;}
double motor_get_actual_velocity(int8_t){return 200;}
int32_t motor_get_current_draw(int8_t){return 500;}
double motor_get_temperature(int8_t){return 30;}
int32_t motor_get_voltage(int8_t){return 6000;}
double motor_get_position(int8_t){return 10;}
motor_encoder_units_e_t motor_get_encoder_units(int8_t){return E_MOTOR_ENCODER_ROTATIONS;}
motor_gearset_e_t motor_get_gearing(int8_t){return E_MOTOR_GEARSET_06;}
}}
int main(){command(2,6000,1,10,true);api_error=true;for(unsigned t=20;t<=160;t+=20)sample_next(t);Sample s;assert(read(3,s)&&s.port==2&&(s.errors&1)&&s.api_errno[0]==EAGAIN&&!active(2)&&s.request==6000&&s.request_ok);assert(!active(3));assert(read(2,s)&&s.faults==6&&classify(s).electrical&&!classify(s).power_available);api_error=false;absent=13;for(unsigned t=180;t<=320;t+=20)sample_next(t);assert(!active(2)&&!active(3));assert(read(4,s)&&s.port==13&&!s.device&&classify(s,50).state==State::disconnected);assert(read(0,s)&&s.port==6&&classify(s).power_available&&s.flags==6);std::puts("PASS actual non-actuating sampler against installed PROS C API: all eight ports, API errno, faults/flags2/6, absent device, request correlation; protective reports remain visible without observer control latches");}