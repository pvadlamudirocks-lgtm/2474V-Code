#include "telemetry_queue.hpp"
#include "pinnacle_logger.hpp"
#include "rapid_calibration.hpp"
#include "pinnacle_config.hpp"
#include "pros/error.h"
#include "pros/distance.h"
#include "pros/device.h"
#include "pros/motors.h"
#include "pros/rotation.h"
#include "pros/imu.h"
#include "pros/rtos.h"
#include <cerrno>
#include <cstdio>
#include <atomic>
namespace robot::pinnacle {
Range readRange(int index){
 Range r;r.timestamp=pros::c::millis();if(index<0||index>=3){r.error=EINVAL;return r;}
 const int p=config::distance_ports[index];errno=0;
 r.device=pros::c::get_plugged_type(p)==pros::c::E_DEVICE_DISTANCE;r.error=errno;
 if(!r.device||r.error)return r;
 errno=0;r.mm=pros::c::distance_get(p);r.distance_error=errno;
 errno=0;r.confidence=pros::c::distance_get_confidence(p);r.confidence_error=errno;
 errno=0;r.size=pros::c::distance_get_object_size(p);r.size_error=errno;
 r.error=r.distance_error?r.distance_error:r.confidence_error?r.confidence_error:r.size_error;
 r.completed_at=pros::c::millis();
 // Conservative working envelope; 9999/no-return and PROS_ERR remain invalid.
 r.valid=!r.error&&r.mm>=20&&r.mm<=2000&&r.confidence>=0&&r.confidence<=63&&r.size>=0&&r.size!=PROS_ERR;
 return r;
}
namespace { 
Capture capture;Pose first{};unsigned first_time=0,last_log=0,still_since=0;bool still=false,first_valid=false,cancelled=false;
Pose previous{};bool previous_valid=false;unsigned previous_time=0;
Mode active_mode=config::calibration_mode;
std::atomic<bool> raw_enabled{false};
unsigned latest_id=0;double latest_lift=NAN;const char* last_rejection="";
int sensor_index=config::calibration_sensor_index;
double known_mm=config::measured_sensor_distance_mm;
void reset_trial(){capture.retry();first_valid=false;still=false;previous_valid=false;cancelled=false;}
void menu_help(){
 telemetry::printf("CAL MENU: :guided :free :undo :review :reset :raw=0/1 | :menu | :mode=0..16 | :distance=INDEX,MM | :retry | :cancel (Enter after each); R2 or Space captures\n");
 for(int i=0;i<=16;++i)telemetry::printf("CAL MODE %d %s\n",i,modeName(static_cast<Mode>(i)));
 telemetry::printf("CAL SENSOR INDEX: 0=P8 left, 1=P9 front, 2=P10 right; mode 16 requires measured distance in mm\n");
}
void prompt(){telemetry::printf("CAL_PROMPT,session=%u,trial=%u,mode=%s,next=%s,R2_or_Space,c_cancel,r_retry\n",capture.session,capture.trial,modeName(active_mode),eventName(active_mode,capture.event));}
}
Mode calibrationMode(){return active_mode;}
bool rawDiagnostics(){return raw_enabled.load();}
const char* calibrationInstruction(){return active_mode==Mode::off?rapid::workflow().instruction():eventName(active_mode,capture.event);}
unsigned calibrationStep(){return active_mode==Mode::off?rapid::workflow().step:capture.event;}
unsigned calibrationLatestId(){return active_mode==Mode::off?rapid::workflow().latest.id:latest_id;}
double calibrationLatestLift(){return active_mode==Mode::off?rapid::workflow().latest.lift:latest_lift;}
const char* calibrationRejection(){return active_mode==Mode::off?(rapid::workflow().rejected?rapid::workflow().rejection:""):last_rejection;}
void shadowTick(unsigned now,Pose pose,double lift,bool stationary){
 if(!config::shadow_localization_enabled)return;
 static std::array<std::array<Range,3>,3> history{};static unsigned samples=0,last=0,logged=0;
 if(samples&&now-last<50)return;
 last=now;
 for(int i=0;i<3;++i)history[i][samples%3]=readRange(i);
 ++samples;if(now-logged<250)return;logged=now;
 for(int i=0;i<3;++i){
  std::array<Range,3> ordered;for(unsigned j=0;j<3;++j)ordered[j]=history[i][(samples+j)%3];
  const auto proposal=shadowCorrection(pose,config::geometry[i],config::shadow_walls[i],ordered,now,stationary?0:unknown,lift,stationary,false);
  telemetry::printf("DISTANCE SHADOW ms=%u port=%d accepted=%d reason=%s original=%.4f,%.4f,%.3f proposed=%.4f,%.4f,%.3f applied=0 sensor_qualified=%d\n",now,config::distance_ports[i],bool(proposal),proposal?"proposal_only":proposal.reason,pose.x,pose.y,pose.heading,proposal.pose.x,proposal.pose.y,proposal.pose.heading,config::geometry[i].calibrated);
 }
}
void calibrationEnd(){if(capture.session){rapid::workflow().guided=false;rapid::workflow().reset();}capture.session=0;still=false;previous_valid=false;first_valid=false;cancelled=false;
 active_mode=config::calibration_mode;sensor_index=config::calibration_sensor_index;known_mm=config::measured_sensor_distance_mm;}
void calibrationMenu(const MenuCommand& cmd,bool allowed){
 if(!config::calibration_only||!allowed||!cmd.session||cmd.session!=capture.session)return;
 switch(cmd.action){
 case MenuAction::guided:active_mode=Mode::off;rapid::command(1);break;
 case MenuAction::free:active_mode=Mode::off;rapid::command(2);break;
 case MenuAction::undo:rapid::command(3);break;
 case MenuAction::review:rapid::command(6);break;
 case MenuAction::reset:rapid::command(5);reset_trial();break;
 case MenuAction::raw:raw_enabled=cmd.value!=0;break;
 case MenuAction::help:menu_help();break;
 case MenuAction::mode:
  if(cmd.value<0||cmd.value>16)break;
  rapid::workflow().guided=false;active_mode=static_cast<Mode>(cmd.value);known_mm=unknown;reset_trial();
  telemetry::printf("CAL SELECT mode=%d %s\n",cmd.value,modeName(active_mode));
  if(active_mode!=Mode::off)prompt();else telemetry::printf("CAL IDLE: :mode=N to begin\n");break;
 case MenuAction::distance:
  if(active_mode!=Mode::sensor_distance||cmd.sensor<0||cmd.sensor>2||cmd.value<20||cmd.value>2000){telemetry::printf("CAL DISTANCE REJECT: select mode 16 and enter valid index,mm\n");break;}
  sensor_index=cmd.sensor;known_mm=cmd.value;reset_trial();
  telemetry::printf("CAL KNOWN RANGE port=%d mm=%.2f\n",config::distance_ports[sensor_index],known_mm);prompt();break;
 case MenuAction::retry:if(rapid::workflow().guided)rapid::command(4);reset_trial();if(active_mode!=Mode::off)prompt();break;
 case MenuAction::cancel:cancelled=true;telemetry::printf("CAL_CANCEL,%u,%u\n",capture.session,capture.trial);break;
 case MenuAction::invalid:telemetry::printf("CAL INVALID MENU: :menu for help\n");break;
 default:break;
 }
}
void calibrationTick(unsigned session,unsigned now,bool mark,int control,Pose pose,double lift,int claw,double lift_target){
 if(!session)return;
 if(capture.session!=session){capture.reset(session);cancelled=false;first_valid=false;still=false;previous_valid=false;last_log=now-config::sample_ms;
  if(config::calibration_only)menu_help();
  if(active_mode!=Mode::off)prompt();}
 if(active_mode==Mode::off)return;
 static unsigned compact_at=0,detail_at=0;
 if(now-compact_at>=rapid::pose_interval_ms){compact_at=now;telemetry::printf("CAL_POSE ms=%u x=%.3f y=%.3f h=%.2f lift=%.2f valid=%d\n",now,pose.x,pose.y,pose.heading,lift,finite(pose)&&std::isfinite(lift));}
 if(control=='c'){cancelled=true;telemetry::printf("CAL_CANCEL,%u,%u\n",session,capture.trial);}
 if(control=='r'){reset_trial();prompt();}
 if(cancelled)return;
 const bool edge=capture.accept(session,now,mark)&&capture.event<eventCount(active_mode);
 if(!edge&&now-last_log<config::sample_ms)return;
 last_log=now;
 bool rpm_ok=true,rpm_feedback_valid=true;double rpm[4];unsigned ri=0;
 for(int port:{6,4,3,2}){errno=0;rpm[ri]=pros::c::motor_get_actual_velocity(port);const bool good=!errno&&std::isfinite(rpm[ri]);rpm_feedback_valid&=good;rpm_ok&=good&&std::abs(rpm[ri])<=config::stationary_rpm;if(!good)rpm[ri]=unknown;++ri;}
 errno=0;const auto raw5=pros::c::rotation_get_position(5);const int e5=errno;
 errno=0;const auto raw7=pros::c::rotation_get_position(7);const int e7=errno;
 errno=0;const double imu=pros::c::imu_get_rotation(20);const int ei=errno;
 errno=0;const auto raw16=pros::c::rotation_get_position(16);const int e16=errno;
 const bool valid=finite(pose)&&std::isfinite(lift)&&rpm_feedback_valid&&!e5&&!e7&&!ei&&!e16&&raw5!=PROS_ERR&&raw7!=PROS_ERR&&raw16!=PROS_ERR&&std::isfinite(imu);
 // Pose drift plus all four RPMs; continuous sample window, never one reading.
 const bool pose_still=previous_valid&&finite(pose)&&std::hypot(pose.x-previous.x,pose.y-previous.y)<=.05&&std::abs(headingError(pose.heading,previous.heading))<=.2&&now-previous_time<=config::sample_ms+50;
 if(valid&&rpm_ok&&pose_still){if(!still){still=true;still_since=now;}}else still=false;
 const bool stationary=still&&now-still_since>=config::stationary_ms;
 previous=pose;previous_valid=valid;previous_time=now;
 const bool detailed=edge||raw_enabled||now-detail_at>=rapid::detail_interval_ms;
 if(detailed)detail_at=now;
 if(detailed)telemetry::printf("CAL_SAMPLE,%u,%u,%u,%u,valid=%d,stationary=%d,x=%.4f,y=%.4f,h=%.3f,lift=%.3f,claw_command=%d,claw_observed=unknown,p5=%ld,p7=%ld,imu=%.3f,p16=%ld,raw_errors=%d/%d/%d/%d,rpm=%.2f/%.2f/%.2f/%.2f,rpm_stationary_valid=%d,lift_command_target=%.3f,raw_read_end_ms=%u\n",
 session,capture.trial,capture.event,now,valid,stationary,pose.x,pose.y,pose.heading,lift,claw,(long)raw5,(long)raw7,imu,(long)raw16,e5,e7,ei,e16,rpm[0],rpm[1],rpm[2],rpm[3],rpm_ok,lift_target,pros::c::millis());
 bool range_valid=false;Range selected_range{};
 if(detailed)for(int i=0;i<3;++i){const auto r=readRange(i);if(i==sensor_index){range_valid=r.valid;selected_range=r;}if(!r.valid&&!mark&&!rawDiagnostics())continue;telemetry::printf("CAL_RANGE,%u,%u,%u,port=%d,ms=%u,mm=%d,confidence=%d,size=%d,error=%d,device=%d,valid=%d,known_mm=%.2f,api_errors=%d/%d/%d,end_ms=%u\n",session,capture.trial,capture.event,config::distance_ports[i],r.timestamp,r.mm,r.confidence,r.size,r.error,r.device,r.valid,i==sensor_index?known_mm:unknown,r.distance_error,r.confidence_error,r.size_error,r.completed_at);}
 if(!edge)return;
 bool accepted=valid&&(movingEvent(active_mode)||stationary);
 if(active_mode==Mode::sensor_distance)accepted&=range_valid&&std::isfinite(known_mm)&&known_mm>=20;
 const auto displacement=relative(first,pose,config::same_heading_deg,config::lateral_residual_in);
 if(capture.event&&first_valid&&!movingEvent(active_mode)&&active_mode!=Mode::lift_positions)
     accepted&=displacement.straight&&displacement.forward<0;
 telemetry::printf("CAL_EVENT,%u,%u,%u,ms=%u,name=%s,accepted=%d,human_marker=1\n",session,capture.trial,capture.event,now,eventName(active_mode,capture.event),accepted);
 if(!accepted){last_rejection=!valid?"raw/odom/motor invalid":!movingEvent(active_mode)&&!stationary?"drive not stationary":active_mode==Mode::sensor_distance?"enter measured distance / verify sensor":"heading/lateral/backoff invalid";telemetry::printf("CAL_INVALID,repeat_event_or_retry_trial,stationary=%d,straight=%d,backoff=%.4f,reason=%s\n",stationary,displacement.straight,-displacement.forward,last_rejection);prompt();return;}
 latest_id=capture.event+1;latest_lift=lift;last_rejection="";
 if(active_mode==Mode::sensor_distance)telemetry::printf("CAL_DISTANCE_RESULT,port=%d,known_mm=%.2f,reading_mm=%d,error_mm=%.2f\n",config::distance_ports[sensor_index],known_mm,selected_range.mm,selected_range.mm-known_mm);
 if(capture.event==0){first=pose;first_time=now;first_valid=true;}
 else if(first_valid){const auto r=relative(first,pose,config::same_heading_deg,config::lateral_residual_in);
 telemetry::printf("CAL_RELATIVE,%u,%u,forward=%.4f,right=%.4f,dh=%.3f,straight=%d,positive_backoff=%.4f,elapsed_ms=%u,moving_event=%d\n",session,capture.trial,r.forward,r.right,r.heading,r.straight,-r.forward,now-first_time,movingEvent(active_mode));
 }
 ++capture.event;prompt();
}
}
