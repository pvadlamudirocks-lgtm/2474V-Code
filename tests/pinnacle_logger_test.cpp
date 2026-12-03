#include "pinnacle_logger.hpp"
#include "pinnacle_config.hpp"
#include "pros/device.h"
#include "pros/distance.h"
#include "pros/motors.h"
#include "pros/rotation.h"
#include "pros/imu.h"
#include "pros/rtos.h"
#include <cerrno>
#include <cassert>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
static unsigned clock_ms=0;static bool missing=false,invalid_raw=false;static double speed=0;
namespace pros::c {
extern "C" {
uint32_t millis(){return clock_ms;}
v5_device_e_t get_plugged_type(uint8_t){return missing?E_DEVICE_NONE:E_DEVICE_DISTANCE;}
int32_t distance_get(uint8_t){return 254;}
int32_t distance_get_confidence(uint8_t){return 63;}
int32_t distance_get_object_size(uint8_t){return 50;}
double motor_get_actual_velocity(int8_t){return speed;}
int32_t rotation_get_position(uint8_t){if(invalid_raw){errno=EIO;return INT32_MAX;}return 123;}
double imu_get_rotation(uint8_t){return 0;}
}
}
int main(){
 using namespace robot::pinnacle;
 assert(readRange(0).valid);missing=true;assert(!readRange(0).valid);missing=false;
 assert(!readRange(-1).valid);assert(!readRange(3).valid);
 const std::string file="work/pinnacle/logger-mode-"+std::to_string(VALKYRIE_PINNACLE_CALIBRATION_MODE)+".txt";
 assert(std::freopen(file.c_str(),"w",stdout));
 auto tick=[&](unsigned t,bool edge,double y=0,int control=0){clock_ms=t;calibrationTick(1,t,edge,control,{0,float(y),0},0,0);};
 if(config::calibration_mode==Mode::gap_preload){
  tick(0,true); // invalid stationary capture does not advance
  tick(200,false);tick(400,true); // reference accepted
  tick(600,false,-3);tick(800,false,-3);tick(1000,true,-3); // positive backoff accepted
  tick(1200,false,0,'r');tick(1400,false);tick(1600,true); // retry trial, new reference
  tick(1800,false,3);tick(2000,false,3);tick(2200,true,3); // forward motion cannot be called a gap
  tick(2400,false,0,'c');tick(2600,true,0); // canceled: no capture
 }else{
  speed=100;tick(0,true);tick(100,true,2); // moving timing events need no stationary gate
 }
 calibrationEnd();clock_ms=3000;calibrationTick(2,3000,false,0,{0,0,0},0,0);
 std::fflush(stdout);
 std::ifstream input(file);std::stringstream ss;ss<<input.rdbuf();const auto log=ss.str();
 assert(log.find("CAL_RANGE")!=std::string::npos&&log.find("claw_observed=unknown")!=std::string::npos);
 if(config::calibration_mode==Mode::gap_preload){
  assert(log.find("name=contact_or_measured_zero_gap,accepted=0")!=std::string::npos);
  assert(log.find("name=scoring_gap,accepted=1")!=std::string::npos);
  assert(log.find("name=scoring_gap,accepted=0")!=std::string::npos);
  assert(log.find("positive_backoff=3.0000")!=std::string::npos);
  assert(log.find("CAL_CANCEL,1,2")!=std::string::npos);
 }else{
  assert(log.find("name=motion_start,accepted=1")!=std::string::npos);
  assert(log.find("name=human_observed_complete,accepted=1")!=std::string::npos);
  assert(log.find("elapsed_ms=100,moving_event=1")!=std::string::npos);
 }
 assert(log.find("session=2,trial=3")!=std::string::npos||log.find("session=2,trial=2")!=std::string::npos);
}
