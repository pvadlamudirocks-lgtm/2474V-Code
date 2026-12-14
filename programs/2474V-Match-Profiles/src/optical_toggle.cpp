#include "telemetry_queue.hpp"
#include "optical_toggle.hpp"
#include "pros/device.h"
#include "pros/optical.h"
#include <cerrno>
#include <cstdio>
namespace robot::toggle_auto {
namespace {Controller controller;unsigned sampled=0;bool initialized=false,configured=false;Reading reading{};double hue=NAN,sat=NAN;int proximity=-1,error=0,requested=0;}
const char* allianceName(){return target==Color::red?"RED":target==Color::blue?"BLUE":"MANUAL";}
void cancel(){controller.cancel();reading={};initialized=false;configured=false;requested=0;}
Diagnostic diagnostic(){return {reading.timestamp,hue,sat,proximity,int(reading.color),error,int(controller.state()),requested,reading.valid};}
void printDiagnostic(Diagnostic d){telemetry::printf("OPTICAL ms=%u target=%s hue=%.2f saturation=%.3f proximity=%d color=%d valid=%d errno=%d auto_state=%d auto_cmd=%d qualified=%d\n",d.timestamp,allianceName(),d.hue,d.saturation,d.proximity,d.color,d.valid,d.error,d.state,d.command,config.qualified);}
namespace {
Reading sampleReading(unsigned now){
 if(!initialized||now-sampled>=50){
  sampled=now;errno=0;const bool device=pros::c::get_plugged_type(optical_port)==pros::c::E_DEVICE_OPTICAL;error=errno;
  if(device&&!error){
   if(!configured){
    errno=0;const auto a=pros::c::optical_set_led_pwm(optical_port,led_pwm);const int led_error=errno;
    errno=0;const auto b=pros::c::optical_set_integration_time(optical_port,integration_ms);const int integration_error=errno;
    error=led_error?led_error:integration_error;
    if(a!=1||b!=1){if(!error)error=EIO;}
    configured=!error;
   }
   if(configured){
    errno=0;hue=pros::c::optical_get_hue(optical_port);if(errno)error=errno;
    errno=0;sat=pros::c::optical_get_saturation(optical_port);if(errno)error=errno;
    errno=0;proximity=pros::c::optical_get_proximity(optical_port);if(errno)error=errno;
    if(error)configured=false;
   }else{hue=sat=NAN;proximity=-1;}
  }else{configured=false;hue=sat=NAN;proximity=-1;}
  initialized=true;reading={classify(classification,hue,sat,proximity),device&&!error&&std::isfinite(hue)&&std::isfinite(sat)&&proximity>=0&&proximity<=255,now};
 }
 return reading;
}
}
int driverCommand(unsigned now,bool driver,bool autonomous,bool manual){
 if(!driver||autonomous){cancel();return 0;} // Driver behavior unchanged.
 sampleReading(now);
 const int command=controller.update(config,target,reading,now,driver,autonomous,manual);
 requested=command;
 return command;
}
namespace { AutoController autonomous_controller; unsigned blue_log_at=0; int blue_log_state=-1; }
void autoToggleReset(unsigned now){cancel();autonomous_controller.reset(now);blue_log_at=now;blue_log_state=-1;}
AutoStep autoToggleCommand(unsigned now){
 const auto r=sampleReading(now);
 const auto step=autonomous_controller.update(config,target,r,now);
 if(target==Color::blue&&(blue_log_state!=int(step.state)||now-blue_log_at>=100u)&&
    (blue_log_state!=int(step.state)||!step.departure_ready)){
  blue_log_state=int(step.state);blue_log_at=now;
  telemetry::printf("AUTO OPTICAL BLUE ms=%u hue=%.2f sat=%.3f prox=%d color=%d valid=%d errno=%d state=%d cmd=%d ready=%d\n",now,hue,sat,proximity,int(r.color),int(r.valid),error,int(step.state),step.command,int(step.departure_ready));
 }
 requested=step.command;return step;
}
}
