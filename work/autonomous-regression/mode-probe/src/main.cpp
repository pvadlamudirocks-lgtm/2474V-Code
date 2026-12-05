#include "main.h"
#include <atomic>
#include <cstdio>
namespace {
std::atomic<unsigned> initialized{0},competition_initialized{0},disabled_count{0},auton_count{0},driver_count{0};
void observe(void*){
 unsigned last=0,previous=256,previous_callbacks=0;
 for(;;){
  const unsigned now=pros::millis(),status=pros::competition::get_status();
  const unsigned callbacks=disabled_count.load()+auton_count.load()+driver_count.load();
  if(status!=previous||callbacks!=previous_callbacks||now-last>=250){
   last=now;previous=status;previous_callbacks=callbacks;
   std::printf("MODE_PROBE_NO_OUTPUT_V1 ms=%u status=%u disabled=%d auton=%d connected=%d field=%d switch=%d callbacks_init=%u callbacks_compinit=%u callbacks_disabled=%u callbacks_auton=%u callbacks_driver=%u\n",now,status,(int)pros::competition::is_disabled(),(int)pros::competition::is_autonomous(),(int)pros::competition::is_connected(),(int)pros::competition::is_field_control(),(int)pros::competition::is_competition_switch(),initialized.load(),competition_initialized.load(),disabled_count.load(),auton_count.load(),driver_count.load());
   pros::screen::print(pros::E_TEXT_MEDIUM,4,5,"MODE PROBE - NO OUTPUT");
   pros::screen::print(pros::E_TEXT_MEDIUM,4,38,"status=%u D=%d A=%d C=%d    ",status,(int)pros::competition::is_disabled(),(int)pros::competition::is_autonomous(),(int)pros::competition::is_connected());
   pros::screen::print(pros::E_TEXT_MEDIUM,4,72,"callbacks D=%u A=%u O=%u    ",disabled_count.load(),auton_count.load(),driver_count.load());
  }
  pros::delay(20);
 }
}
}
void initialize(){++initialized;static pros::Task observer(observe,nullptr,TASK_PRIORITY_DEFAULT,TASK_STACK_DEPTH_DEFAULT,"mode evidence");}
void competition_initialize(){++competition_initialized;}
void disabled(){++disabled_count;}
void autonomous(){++auton_count;}
void opcontrol(){++driver_count;}
