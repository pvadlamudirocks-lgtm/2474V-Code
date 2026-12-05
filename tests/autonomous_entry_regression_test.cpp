#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "lift_control.hpp"
namespace pros{inline unsigned status=2;inline unsigned now_ms=1000;unsigned millis(){return now_ms;}namespace competition{bool is_field_control(){return (status&12)==12;}}}
using robot::mechanisms::LiftMode;namespace mechanisms=robot::mechanisms;
namespace autons{inline bool school=true;bool school_preload_mode(){return school;}}
namespace telemetry{int printf(const char*,...){return 0;}}
inline std::atomic<bool> ready=true,faulted=true,stop_pending=false,mechanisms_ready=true,odom_ready=true,low_power=false,standalone_calibration=false;
inline const char* reason="previous fault";struct Mutex{}transition_mutex,mechanism_mutex,output_mutex;struct Lock{Lock(Mutex&){}operator bool()const{return true;}};
inline bool emergency=true,sensors=true,drive=true,zero=true,mode=true,mechanism=true,claw_known=true,mech_fault=false;inline double p=120;inline bool skip_home=false;inline unsigned zero_calls=0;
bool auton_mode(){return mode&&(pros::status&2)&&!(pros::status&1);}bool emergency_clear(){return emergency;}void lock_timeout(const char*){}void revoke(const char*,bool){}void drain_native(){}bool sensors_healthy(){return sensors;}bool native_health(bool,bool,bool nohome){skip_home=nohome;return drive&&(nohome||std::abs(p)<=3);}bool raw_zero(){++zero_calls;return zero;}
struct Hardware{bool write_lift(int){++zero_calls;return zero;}bool write_toggle(int){++zero_calls;return zero;}bool healthy(){return mechanism;}double lift_position(){return p;}}mechanism_hw;
inline unsigned opened=0;inline bool claw_ack=true;struct Mechanism{bool pinnacle_claw(bool open){if(claw_ack&&open)++opened;return claw_ack;}struct Status{bool fault;struct{LiftMode mode;}lift;bool claw_known;};Status status(){return {mech_fault,{LiftMode::idle},claw_known};}}mechanism_controller;
namespace continuity{struct Ledger{void resolve_global(unsigned){}}ledger;}
#include "entry_under_test.hpp"
#include "mode_under_test.hpp"
struct Pose{double x=-19.238,y=12.209,theta=297.975;};struct Chassis{bool moving=false;Pose pose{};bool isInMotion(){return moving;}Pose getPose(){return pose;}}chassis;
inline bool complete=false,school_preload=true;inline std::atomic<bool> pinnacle_active=true;inline unsigned now=1000,hold_start=700,started=0;inline constexpr unsigned pinnacle_deadline_ms=15000;inline double score=82.27;inline const char* failure=nullptr;inline robot::mechanisms::LiftStatus st{};
bool autonomous_allowed(){return auton_mode();}bool test_mode_ok(){return mode_under_test(false,true);}
void release_under_test(){constexpr float gx=-19.238f,gy=12.209f,gh=297.975f;constexpr double position_tol=1,heading_tol=4,transit_position_tol=2,transit_heading_tol=8,diagnostic_tolerance_deg=4;
#include "arrival_under_test.hpp"
#include "release_under_test.hpp"
}
void reset(){opened=0;claw_ack=true;complete=false;failure=nullptr;pinnacle_active=true;chassis={};st={};st.settled=true;pros::now_ms=1000;now=1000;ready=true;faulted=true;stop_pending=false;mechanisms_ready=odom_ready=true;standalone_calibration=false;emergency=sensors=drive=zero=mode=mechanism=claw_known=true;mech_fault=false;p=120;skip_home=false;zero_calls=0;autons::school=true;pros::status=2;}
int main(){
 for(unsigned s:{2u,6u,14u}){reset();pros::status=s;assert(mode_under_test(false,true));assert(entry_under_test()&&!faulted&&skip_home&&zero_calls);}
 for(unsigned s:{0u,1u,3u,15u}){reset();pros::status=s;assert(!mode_under_test(false,true));assert(!entry_under_test());}
 reset();pros::status=14;assert(!mode_under_test(true,false));reset();standalone_calibration=true;assert(!mode_under_test(false,true));
 reset();drive=false;assert(!entry_under_test()&&faulted);reset();zero=false;assert(!entry_under_test()&&faulted);reset();emergency=false;assert(!entry_under_test()&&faulted);reset();stop_pending=true;assert(!entry_under_test()&&faulted);reset();p=NAN;assert(!entry_under_test()&&faulted);
 reset();autons::school=false;assert(!entry_under_test()); // do not remove other routines' staging prerequisites
 robot::mechanisms::LiftControl lift;assert(lift.adopt_existing_reference(120,0));assert(lift.target(211.73,4000,robot::mechanisms::Finish::hold,true,120,0));
 reset();p=82.27;release_under_test();assert(complete&&opened==1);
 reset();p=100;release_under_test();assert(!complete&&!opened&&failure);
 reset();p=82.27;chassis.pose.x+=2;release_under_test();assert(!complete&&!opened);
 reset();p=82.27;chassis.pose.theta+=10;release_under_test();assert(!complete&&!opened);
 reset();p=82.27;chassis.moving=true;release_under_test();assert(!complete&&!opened);
 reset();p=82.27;st.settled=false;release_under_test();assert(!complete&&!opened);
 reset();p=82.27;emergency=false;release_under_test();assert(!complete&&!opened);
 reset();p=82.27;pros::status=3;release_under_test();assert(!complete&&!opened);
 reset();p=82.27;pros::now_ms=15000;release_under_test();assert(!complete&&!opened);
 reset();p=82.27;claw_ack=false;release_under_test();assert(!complete&&!opened&&failure);
 puts("PASS actual release guard: settled score/pose/heading, stopped chassis, mode/A/deadline and claw acknowledgement");
 puts("PASS actual autonomous entry/mode predicate: official field and Timed Run, no driver/disabled override, school nonzero P16 reference, zero/sensor/emergency guards and no homing adoption");
}
