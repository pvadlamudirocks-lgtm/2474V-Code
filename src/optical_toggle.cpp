#include "telemetry_queue.hpp"
#include "optical_toggle.hpp"
#include "pros/device.h"
#include "pros/optical.h"
#include <cerrno>
#include <cstdio>
namespace robot::toggle_auto {
namespace {Controller controller;unsigned sampled=0;bool initialized=false;Reading reading{};double hue=NAN,sat=NAN;int proximity=-1,error=0,requested=0;}
const char* allianceName(){return target==Color::red?"RED":target==Color::blue?"BLUE":"MANUAL";}
void cancel(){controller.cancel();reading={};initialized=false;requested=0;}
Diagnostic diagnostic(){return {reading.timestamp,hue,sat,proximity,int(reading.color),error,int(controller.state()),requested,reading.valid};}
void printDiagnostic(Diagnostic d){telemetry::printf("OPTICAL ms=%u target=%s hue=%.2f saturation=%.3f proximity=%d color=%d valid=%d errno=%d auto_state=%d auto_cmd=%d qualified=%d\n",d.timestamp,allianceName(),d.hue,d.saturation,d.proximity,d.color,d.valid,d.error,d.state,d.command,config.qualified);}
int driverCommand(unsigned now,bool driver,bool autonomous,bool manual){
 if(!driver||autonomous){cancel();return 0;} // No Optical API dependency in autonomous.
 if(!initialized||now-sampled>=50){
  sampled=now;errno=0;const bool device=pros::c::get_plugged_type(optical_port)==pros::c::E_DEVICE_OPTICAL;error=errno;
  if(device&&!error){
   if(!initialized){errno=0;const auto a=pros::c::optical_set_led_pwm(optical_port,led_pwm);const auto b=pros::c::optical_set_integration_time(optical_port,integration_ms);error=errno;if(a!=1||b!=1)error=EIO;}
   errno=0;hue=pros::c::optical_get_hue(optical_port);if(errno)error=errno;
   errno=0;sat=pros::c::optical_get_saturation(optical_port);if(errno)error=errno;
   errno=0;proximity=pros::c::optical_get_proximity(optical_port);if(errno)error=errno;
  }else{hue=sat=NAN;proximity=-1;}
  initialized=true;reading={classify(classification,hue,sat,proximity),device&&!error&&std::isfinite(hue)&&std::isfinite(sat)&&proximity>=0&&proximity<=255,now};
 }
 const int command=controller.update(config,target,reading,now,driver,autonomous,manual);
 requested=command;
 return command;
}
}
