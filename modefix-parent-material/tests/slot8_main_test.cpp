#include <cassert>
#include <iostream>
// Compile the ACTUAL main.cpp against deterministic I/O/task mocks.
#include "../RED/src/main.cpp"
namespace test {
unsigned init=0,prepare=0,runs=0,accepted=0,drivers=0,disabled=0,finished_at=0;
unsigned route_duration=30,prepare_delay=0;bool output_owner=false;
}
namespace robot {
void initialize_robot(){++test::init;}
bool prepare_new_autonomous_period(){++test::prepare;sim::clock+=test::prepare_delay;return true;}
const char* stop_reason(){return "ready";}
void disable_robot(){++test::disabled;test::output_owner=false;}
bool sensors_healthy(){return true;}
void run_driver(){assert(!test::output_owner);++test::drivers;
 while(!pros::competition::is_disabled()&&!pros::competition::is_autonomous())pros::delay(5);
}
}
namespace autons {
bool scoring_calibration_mode(){return false;}bool passive_offset_mode(){return false;}void start_passive_offset_recorder(){}
void run_selected(){++test::runs;const unsigned begin=sim::clock;
 if(!robot::competition::active())return;
 ++test::accepted;test::output_owner=true;
 while(robot::competition::allowed(sim::clock)&&sim::clock-begin<test::route_duration)pros::delay(5);
 // Model the existing revoke/drain contract; actual writer/drain are tested separately.
 test::output_owner=false;test::finished_at=sim::clock;
}
}
void reset(){
 test::prepare_delay=0;request=0;auton_callbacks=0;last_auton_status=256;sim::clock=0;sim::step={};
 robot::competition::end();sim::mode={true,true,false,false,true};robot::competition::observeMode(sim::mode,0);
 test::prepare=test::runs=test::accepted=test::drivers=test::disabled=test::finished_at=0;test::output_owner=false;
}
void service(){try{competition_service(nullptr);}catch(const sim::Stop&){} }
int main(){
 reset();initialize();assert(test::init==1);assert(sim::service);
 sim::stop_at=210;bool a=false,b=false,c=false,d=false,e=false,f=false;
 sim::step=[&](unsigned t){
  if(t>=10&&!a){a=true;sim::mode={false,false,false,true,false};post(Mode::autonomous);}
  if(t>=25&&!b){b=true;post(Mode::autonomous);post(Mode::autonomous);}
  if(t>=60&&!c){c=true;sim::mode={true,true,false,false,false};/* deliberately missed driver callback */}
  if(t>=85&&!d){d=true;sim::mode.disabled=true;disabled();}
  if(t>=100&&!e){e=true;sim::mode={false,false,false,true,false};post(Mode::autonomous);}
  if(t>=150&&!f){f=true;sim::mode={false,false,false,false,false};/* standalone driver, no callback */}
 };service();assert(test::runs==2&&test::accepted==2&&test::drivers==2&&test::init==1);
 reset();test::route_duration=100000;sim::stop_at=robot::competition::duration(robot::competition::selected)+1000;
 a=b=false;sim::step=[&](unsigned t){if(t>=10&&!a){a=true;sim::mode={true,true,false,true,false};post(Mode::autonomous);}
  if(t>=robot::competition::duration(robot::competition::selected)+100&&!b){b=true;sim::mode={false,false,false,false,false};}
 };service();assert(test::runs==1&&test::accepted==1&&test::drivers==1);
 assert(test::finished_at==10+robot::competition::duration(robot::competition::selected)-350);
 reset();test::prepare_delay=500;test::route_duration=100000;sim::stop_at=16000;a=b=false;
 sim::step=[&](unsigned t){if(t>=10&&!a){a=true;sim::mode={false,false,false,true,false};post(Mode::autonomous);}if(t>=15100&&!b){b=true;sim::mode={false,false,false,false,false};}};
 service();assert(test::runs==1&&test::finished_at==14660&&test::drivers==1); // startup charged to same15s clock
 reset();test::route_duration=100000;sim::stop_at=200;a=b=c=false;
 sim::step=[&](unsigned t){if(t>=10&&!a){a=true;sim::mode={true,true,false,true,false};post(Mode::autonomous);}
  if(t>=25&&!b){b=true;sim::mode.disabled=true;disabled();}
  if(t>=40&&!c){c=true;sim::mode={false,false,false,false,false};}
 };service();assert(test::runs==1&&test::drivers==1&&!test::output_owner&&test::finished_at<=30);
 reset();test::route_duration=20;sim::stop_at=120;a=b=false;
 sim::step=[&](unsigned t){if(t>=10&&!a){a=true;sim::mode={true,false,true,true,false};post(Mode::autonomous);}
  if(t>=70&&!b){b=true;sim::mode={true,false,true,false,false};post(Mode::driver);}
 };service();assert(test::runs==1&&test::drivers==1);
 assert(test::accepted==(robot::competition::selected==robot::competition::Profile::match_preload?1u:0u));
 reset();sim::mode={false,false,false,false,false};sim::stop_at=40;sim::step={};service();
 assert(test::runs==0&&test::drivers==1&&test::init==1);
 reset();sim::mode=robot::competition::decodeStatus(5);sim::stop_at=60;a=false;
 sim::step=[&](unsigned t){if(t>=20&&!a){a=true;sim::mode=robot::competition::decodeStatus(0);}};
 service();assert(test::runs==0&&test::drivers==1); //5->0 is not an autonomous signal
 std::cout<<"PASS actual main dispatch: duplicate callbacks, real boundaries, deadline, disable, field/switch and standalone driver; profile="<<unsigned(robot::competition::selected)<<"\n";
}
