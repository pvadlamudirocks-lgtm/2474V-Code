#include "pinnacle_logger.hpp"
#include "rapid_calibration.hpp"
#include "pinnacle_config.hpp"
#include "pros/device.h"
#include "pros/distance.h"
#include "pros/motors.h"
#include "pros/rotation.h"
#include "pros/imu.h"
#include "pros/rtos.h"
#include <cassert>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
static unsigned clock_ms=0;static bool missing=false;static int mm=254;
namespace pros::c { extern "C" {
uint32_t millis(){return clock_ms;}
v5_device_e_t get_plugged_type(uint8_t){return missing?E_DEVICE_NONE:E_DEVICE_DISTANCE;}
int32_t distance_get(uint8_t){return mm;}
int32_t distance_get_confidence(uint8_t){return 63;}
int32_t distance_get_object_size(uint8_t){return 50;}
double motor_get_actual_velocity(int8_t){return 0;}
int32_t rotation_get_position(uint8_t){return 0;}
double imu_get_rotation(uint8_t){return 0;}
}}
using namespace robot::pinnacle;
int main(){
 static_assert(config::calibration_only);
 CalibrationMenu parser;
 auto parse=[&](const std::string& s,unsigned session=1,bool allowed=true){MenuCommand out{};for(char c:s){auto x=parser.feed(c,session,allowed);if(x.action!=MenuAction::none)out=x;}return out;};
 assert(parse(":mode=1\n",1,false).action==MenuAction::none);
 assert(parse(":mode=17\n").action==MenuAction::invalid);
 assert(parse(":distance=3,254\n").action==MenuAction::invalid);
 assert(parse(":distance=1,19\n").action==MenuAction::invalid);
 assert(parse(":mode=2junk\n").action==MenuAction::invalid);
 assert(parse(":"+std::string(60,'x')+"\n").action==MenuAction::invalid);
 assert(!parser.pending());
 parse(":mode=");assert(parse("1\n",2).action==MenuAction::none);
 assert(parse(":menu\r\n").action==MenuAction::help);
 assert(parse(":guided\n").action==MenuAction::guided);assert(parse(":free\n").action==MenuAction::free);
 assert(parse(":undo\n").action==MenuAction::undo);assert(parse(":review\n").action==MenuAction::review);
 assert(parse(":reset\n").action==MenuAction::reset);assert(parse(":raw=1\n").value==1);
 assert(parse(":raw=0\n").action==MenuAction::raw);assert(parse(":guided\n",1,false).action==MenuAction::none);
 rapid::post_ui_action(1,1);assert(rapid::take_ui_action(1)==1);assert(rapid::take_ui_action(1)==0);
 rapid::post_ui_action(1,2);assert(rapid::take_ui_action(2)==0);assert(rapid::take_ui_action(1)==0);
 rapid::post_ui_action(0,1);assert(rapid::take_ui_action(1)==0);
 assert(std::freopen("work/pinnacle/menu-test.log","w",stdout));
 auto tick=[&](unsigned t,bool mark=false,double y=0,unsigned session=1){clock_ms=t;calibrationTick(session,t,mark,0,{0,float(y),0},0,0);};
 tick(0);assert(calibrationMode()==Mode::off);
 for(int mode=1;mode<=16;++mode){calibrationMenu(parse(":mode="+std::to_string(mode)+"\n"),true);assert(calibrationMode()==static_cast<Mode>(mode));}
 calibrationMenu(parse(":mode=0\n"),true);assert(calibrationMode()==Mode::off);
 calibrationMenu(parse(":mode=1\n"),false);assert(calibrationMode()==Mode::off);
 calibrationMenu(parse(":mode=1\n",2),true);assert(calibrationMode()==Mode::off);
 calibrationMenu(parse(":mode=1\n"),true);assert(calibrationMode()==Mode::gap_preload);
 tick(200);tick(400);tick(600,true);tick(800,false,-3);tick(1000,false,-3);tick(1200,true,-3);
 calibrationMenu(parse(":mode=16\n"),true);assert(calibrationMode()==Mode::sensor_distance);
 tick(1400);tick(1600);tick(1800,true); // must reject unknown known distance
 calibrationMenu(parse(":distance=2,250\n"),true);
 tick(2000);tick(2200);missing=true;tick(2400,true);missing=false;tick(2600,true); // valid reading error +4mm
 calibrationMenu(parse(":cancel\n"),true);tick(2800,true);
 calibrationMenu(parse(":retry\n"),true);tick(3000);tick(3200);tick(3400,true);
 calibrationMenu(parse(":mode=0\n"),true);assert(calibrationMode()==Mode::off);
 calibrationMenu(parse(":mode=8\n"),true);assert(calibrationMode()==Mode::lift_positions);
 calibrationEnd();tick(3600,false,0,2);assert(calibrationMode()==Mode::off);
 calibrationMenu(parse(":mode=3\n"),true);assert(calibrationMode()==Mode::off);
 std::fflush(stdout);std::ifstream in("work/pinnacle/menu-test.log");std::stringstream ss;ss<<in.rdbuf();const auto log=ss.str();
 assert(log.find("name=scoring_gap,accepted=1")!=std::string::npos);
 assert(log.find("positive_backoff=3.0000")!=std::string::npos);
 assert(log.find("name=known_measured_distance,accepted=0")!=std::string::npos);
 assert(log.find("CAL_DISTANCE_RESULT,port=10,known_mm=250.00,reading_mm=254,error_mm=4.00")!=std::string::npos);
 assert(log.find("CAL_CANCEL")!=std::string::npos);
}
