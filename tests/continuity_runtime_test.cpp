#include "motor_health.hpp"
#include "continuity.hpp"
#include <cassert>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <functional>
#include <cstdio>
#include <cstdarg>
#include <vector>
enum class Owner{none,driver,autonomous,lift_test};
namespace pros {
inline unsigned clock=1000;inline bool disabled=false,autonomous=false;inline unsigned millis(){return clock;}inline std::function<void(unsigned)> delay_hook;inline void delay(unsigned n){if(delay_hook)delay_hook(n);clock+=n;}
enum controller_digital_e_t{E_CONTROLLER_DIGITAL_A,E_CONTROLLER_DIGITAL_L1,E_CONTROLLER_DIGITAL_L2,E_CONTROLLER_DIGITAL_R1,E_CONTROLLER_DIGITAL_DOWN,E_CONTROLLER_DIGITAL_B,E_CONTROLLER_DIGITAL_X};
inline constexpr int E_CONTROLLER_ANALOG_LEFT_Y=0,E_CONTROLLER_ANALOG_RIGHT_X=1;
enum class MotorBrake{brake,coast};
struct Mutex{bool deny=false,owned=false;unsigned waits=0,gives=0,last=0;bool take(unsigned t){++waits;last=t;if(deny)return false;assert(!owned);owned=true;return true;}void give(){assert(owned);owned=false;++gives;}};
struct MotorGroup{bool fail_zero=false,fail_nonzero=false,fail_brake=false;int command=0,nonzero=0,zeros=0;std::function<void()> hook;int move_voltage(int v){if(v)++nonzero;else ++zeros;if((v?fail_nonzero:fail_zero)){errno=5;return -1;}command=v;if(v&&hook)hook();return 1;}int set_brake_mode_all(MotorBrake){if(fail_brake){errno=5;return -1;}return 1;}};
namespace competition{inline bool is_disabled(){return disabled;}inline bool is_autonomous(){return autonomous;}}
}
namespace hw {inline pros::MotorGroup left,right;struct Controller{int y=0,x=0;bool held[7]{};int is_connected();int get_analog(int k){return k?x:y;}int get_digital(int k);};inline Controller controller;}
namespace telemetry {inline int printf(const char*,...){return 0;}}
namespace motion_log{inline void publish_recovery(const char*){}}
namespace robot {namespace commissioning{struct DriveOutput{int left=0,right=0;bool active=false;};}namespace toggle_auto{inline void cancel(){}inline int driverCommand(unsigned,bool,bool,bool){return 0;}}namespace mechanisms{enum class Mode{driver,autonomous};namespace config{inline constexpr int toggle_power=127;}struct DriverInput{bool l1=false,l2=false,down_edge=false,r1_edge=false,b=false,x=false;int automatic_toggle=0;};}namespace pinnacle::config{inline constexpr bool calibration_only=false;}void stop_mechanisms();inline bool sensors_ok=true;inline bool sensors_healthy(){return sensors_ok;}}
inline std::atomic<Owner> owner{Owner::driver};inline std::atomic<bool> ready{true},faulted{false},stop_pending{false},pinnacle_active{false},overlap_diagnostic{false},pinnacle_field_session{false},odom_started{false};
inline constexpr unsigned pinnacle_deadline_ms=15000;inline std::atomic<unsigned> active_pinnacle_deadline_ms{15000},driver_beat{1000};inline std::atomic<int> left_command{0},right_command{0};inline std::atomic<const char*> reason{"driver"};inline std::atomic<bool> mechanisms_ready{true};
inline pros::Mutex output_mutex,mechanism_mutex,transition_mutex;using Lock=robot::continuity::Guard<pros::Mutex>;
inline bool driver_mechanism_session=true,auton_mechanism_session=false,isolated_toggle_authorized=false,isolated_toggle_failed=false;inline std::atomic<bool> driver_read_hold{false};inline robot::motor_health::ReadBudget driver_read_budget;inline std::atomic<unsigned> low_power_started{0};
struct Hardware{bool lift_zero=true,toggle_zero=true;int lift_attempts=0,toggle_attempts=0,last_toggle=0;double lift_position(){return 0;}bool write_lift(int){++lift_attempts;return lift_zero;}bool write_toggle(int v){++toggle_attempts;last_toggle=v;return toggle_zero;}} mechanism_hw;
struct Mechanism{struct Status{bool claw_known=true,claw_open=true;};Status status(){return {};}bool begin(robot::mechanisms::Mode,unsigned){return true;}bool driver_tick(robot::mechanisms::DriverInput,unsigned){return true;}bool stop(){return true;}bool auton_tick(unsigned){return true;}}mechanism_controller;
inline int recorded_toggle=0;void record_toggle_command(int v){recorded_toggle=v;}
inline bool controller=true,a=false;int hw::Controller::is_connected(){return ::controller?1:0;}int hw::Controller::get_digital(int k){return k==pros::E_CONTROLLER_DIGITAL_A?int(a):int(held[k]);}bool emergency_clear(){return controller&&!a;}bool driver_mode(){return !pros::disabled&&!pros::autonomous;}void drain_native(){}
struct Chassis{void cancelAllMotions(){}}chassis;
template<class F>bool checked_write(F f){errno=0;return f()==1&&!errno;}
inline std::atomic<unsigned> lift_test_beat{1000},lift_test_started{1000};inline constexpr unsigned lift_test_deadline_ms=12000;
bool auton_mode(){return !pros::disabled&&pros::autonomous;}bool low_power_expired(){return false;}
#ifndef PROS_ERR
#define PROS_ERR 2147483647
#endif
inline bool autonomous_mechanisms_qualified=true;inline std::atomic<bool> low_power{false};inline unsigned baseline_faults[22]{},last_drive_current_log[22]{};inline bool drive_current_warning[22]{};bool strict_session_mode_ok(){return true;}
namespace pros::c{inline unsigned faults[22]{};inline bool read_error=false;inline int transient_reads=0;inline double temperature=30;inline int current=500,current_limit=2500;unsigned motor_get_faults(int p){if(read_error||transient_reads>0){errno=5;if(transient_reads>0)--transient_reads;}return faults[p];}double motor_get_temperature(int){return temperature;}int motor_get_current_draw(int){return current;}int motor_get_current_limit(int){if(current_limit==PROS_ERR)errno=5;return current_limit;}}
struct Geometry{bool lift_mounted=true,stack_visibility_qualified=false,calibrated=true;double x=0,y=0,yaw=0,lift=0,lift_tolerance=1;};inline Geometry geometry;inline bool latest_lift_settled_=true;const Geometry* selectedGeometry(int,double){return &geometry;}
namespace robot {bool health_recovery_neutral();bool driver_health_recovery_pending();}
#include "runtime_under_test.hpp"
#include "driver_neutral_under_test.hpp"
void driver_entry_under_test(){using namespace robot;
#include "driver_entry_under_test.hpp"
}
void reset(){hw::controller={};robot::sensors_ok=true;owner=Owner::driver;ready=true;faulted=false;stop_pending=false;mechanisms_ready=true;pinnacle_active=false;reason="driver";driver_beat=pros::clock=1000;pros::disabled=pros::autonomous=false;controller=true;a=false;pros::delay_hook={};hw::left={};hw::right={};output_mutex={};mechanism_mutex={};transition_mutex={};mechanism_hw={};driver_mechanism_session=true;isolated_toggle_authorized=isolated_toggle_failed=false;driver_read_hold=false;driver_read_budget={};for(auto& f:robot::motor_health::electrical_fault_active)f=false;for(auto& f:robot::motor_health::fault_history_mask)f=0;pros::c::read_error=false;pros::c::transient_reads=0;pros::c::temperature=30;pros::c::current=500;pros::c::current_limit=2500;for(auto& f:pros::c::faults)f=0;}
int main(){using namespace robot;using commissioning::DriveOutput;
 reset();assert(begin_driver()&&owner==Owner::driver&&!faulted&&pros::clock==1000); // ordinary healthy entry has no recovery-only delay
 reset();pros::c::faults[2]=2;assert(!begin_driver());pros::c::faults[2]=0;assert(begin_driver()&&owner==Owner::driver&&pros::clock==1020); // resolved health still requires three fresh passes

 for(int p:{2,3})for(unsigned bits:{2u,6u}){
  reset();pros::c::faults[p]=bits;hw::controller.y=50;unsigned waits=0;
  pros::delay_hook=[&](unsigned n){if(n==50){assert(!hw::left.nonzero&&!hw::right.nonzero);++waits;pros::c::faults[p]=0;if(waits>=2)hw::controller.y=0;}};
  driver_entry_under_test();assert(waits>=2&&owner==Owner::driver&&!faulted&&!motor_health::active(p)&&!hw::left.nonzero&&!hw::right.nonzero);pros::delay_hook={};
 }
 reset();assert(health_recovery_neutral());hw::controller.y=6;assert(!health_recovery_neutral());hw::controller.y=0;hw::controller.held[pros::E_CONTROLLER_DIGITAL_B]=true;assert(!health_recovery_neutral());reset();a=true;assert(!health_recovery_neutral());reset();controller=false;assert(!health_recovery_neutral());
 reset();pros::c::faults[2]=2;assert(!begin_driver()&&driver_health_recovery_pending());driver_heartbeat();assert(!recover_driver_output());pros::c::faults[2]=0;unsigned good_waits=0;pros::delay_hook=[&](unsigned n){if(n==10)++good_waits;};assert(recover_driver_output()&&good_waits==2&&!faulted&&!motor_health::drive_fault_active());pros::delay_hook={};assert(!hw::left.nonzero&&!hw::right.nonzero);
 reset();pros::c::faults[2]=2;assert(!begin_driver());pros::c::faults[2]=0;pros::delay_hook=[](unsigned){pros::c::faults[2]=2;};assert(!recover_driver_output()&&owner==Owner::none&&faulted&&!hw::left.nonzero&&!hw::right.nonzero);pros::delay_hook={};
 reset();pros::c::faults[2]=2;assert(!begin_driver());pros::c::faults[2]=0;hw::left.fail_zero=true;assert(!recover_driver_output()&&owner==Owner::none&&faulted);

 reset();{motor_health::Sample observed;observed.port=2;observed.device=1;observed.faults=2;motor_health::publish(3,observed);assert(!motor_health::drive_fault_active());assert(driver_output({2000,2000,true},false));pros::c::faults[2]=2;pros::clock=1100;driver_beat=1100;monitor_once(nullptr);assert(owner==Owner::none&&faulted&&motor_health::active(2)&&hw::left.command==0&&hw::right.command==0);}
 reset();sensors_ok=false;mechanisms_ready=false;assert(begin_driver());assert(driver_output({2000,2000,true},false));monitor_once(nullptr);assert(owner==Owner::driver&&!faulted);
 reset();owner=Owner::none;faulted=true;reason="control lock timeout";output_mutex.deny=true;assert(!recover_driver_output());assert(owner==Owner::none&&faulted&&!hw::left.nonzero&&!hw::right.nonzero);
 reset();owner=Owner::none;faulted=true;reason="control lock timeout";pros::c::faults[2]=2;assert(!recover_driver_output());assert(owner==Owner::none&&faulted&&!hw::left.nonzero&&!hw::right.nonzero);
 reset();owner=Owner::none;faulted=true;reason="control lock timeout";pros::autonomous=true;assert(!recover_driver_output());
 reset();owner=Owner::none;faulted=true;reason="control lock timeout";controller=false;assert(!recover_driver_output());
 reset();pros::c::current_limit=PROS_ERR;assert(begin_driver());assert(owner==Owner::driver&&!faulted);
 reset();pros::c::current_limit=PROS_ERR;pros::c::faults[2]=2;assert(!begin_driver());assert(owner==Owner::none&&faulted);
 reset();assert(driver_output({2000,2000,true},false));assert(hw::left.command==2000&&hw::right.command==2000);
 reset();output_mutex.deny=true;assert(!driver_output({2000,2000,true},false));assert(owner==Owner::none&&faulted&&stop_pending);assert(!output_mutex.gives&&output_mutex.last==5&&hw::left.nonzero==0);service_pending_stop();assert(stop_pending);output_mutex.deny=false;service_pending_stop();assert(!stop_pending&&faulted&&owner==Owner::none);assert(recover_driver_output());assert(owner==Owner::driver&&!faulted&&hw::left.command==0&&hw::right.command==0&&!hw::left.nonzero&&!hw::right.nonzero);
 reset();hw::left.fail_nonzero=true;assert(!driver_output({2000,2000,true},false));assert(!hw::right.nonzero&&faulted);hw::left.fail_nonzero=false;assert(recover_driver_output());assert(owner==Owner::driver&&!faulted&&hw::left.command==0&&hw::right.command==0&&!driver_mechanism_session);
 reset();hw::right.fail_nonzero=true;assert(!driver_output({2000,2000,true},false));assert(hw::left.command==0&&hw::right.command==0);
 reset();hw::left.fail_brake=true;assert(!driver_output({2000,2000,true},false));assert(stop_pending&&owner==Owner::none);assert(!recover_driver_output());
 reset();owner=Owner::none;faulted=true;reason="driver heartbeat";assert(recover_driver_output());assert(owner==Owner::driver&&!faulted);
 reset();owner=Owner::none;faulted=true;reason="driver heartbeat";driver_beat=899;assert(!recover_driver_output());assert(faulted&&owner==Owner::none);
 for(const char* why:{"sensor failure","motor electrical","A/disconnected","competition mode"}){reset();owner=Owner::none;faulted=true;reason=why;assert(!recover_driver_output());}
 reset();owner=Owner::none;faulted=true;reason="driver heartbeat";a=true;assert(!recover_driver_output());reset();owner=Owner::none;faulted=true;reason="driver heartbeat";controller=false;assert(!recover_driver_output());
 reset();hw::left.hook=[](){owner=Owner::none;faulted=true;};assert(!driver_output({2000,2000,true},false));assert(hw::right.nonzero==0&&hw::left.command==0);
 reset();hw::left.hook=[](){pros::disabled=true;};assert(!driver_output({2000,2000,true},false));assert(hw::right.nonzero==0);
 reset();mechanism_hw.lift_zero=false;assert(!quarantine_driver_mechanisms());assert(mechanism_hw.toggle_attempts>0&&stop_pending&&faulted&&owner==Owner::none);service_pending_stop();assert(stop_pending);mechanism_hw.lift_zero=true;service_pending_stop();assert(!stop_pending&&faulted);
 reset();assert(quarantine_driver_mechanisms());assert(!mechanisms_ready&&owner==Owner::driver&&!faulted);assert(driver_output({1000,1000,true},false));
 reset();transition_mutex.deny=true;assert(!begin_driver());assert(faulted&&stop_pending&&owner==Owner::none&&!transition_mutex.gives);
 reset();hw::left.fail_zero=true;assert(!begin_driver());assert(owner==Owner::none&&faulted&&stop_pending);
 reset();pros::disabled=true;assert(!begin_driver());reset();assert(begin_driver());assert(owner==Owner::driver&&!faulted&&hw::left.command==0);
 reset();owner=Owner::none;faulted=true;reason="driver heartbeat";mechanism_hw.toggle_zero=false;assert(!recover_driver_output());assert(owner==Owner::none&&faulted);
 reset();pros::clock=1100;monitor_once(nullptr);assert(owner==Owner::driver&&!faulted);pros::clock=1101;monitor_once(nullptr);assert(owner==Owner::none&&faulted&&!std::strcmp(reason,"driver heartbeat"));driver_heartbeat();assert(recover_driver_output());
 reset();driver_beat=0xffffffc0u;pros::clock=10;monitor_once(nullptr);assert(owner==Owner::driver);pros::clock=50;monitor_once(nullptr);assert(owner==Owner::none&&faulted);
 reset();transition_mutex.deny=true;monitor_once(nullptr);assert(owner==Owner::driver&&!faulted&&!stop_pending); // expected background contention defers observation
 for(int port:{2,3,4,6})for(unsigned bits:{2u,8u,16u}){reset();pros::c::faults[port]=bits;assert(!begin_driver());assert(owner==Owner::none);reset();pros::c::faults[port]=bits;assert(!native_health(false,true));}
 reset();pros::c::faults[2]=2;pros::clock=2000;monitor_once(nullptr);assert(owner==Owner::none&&faulted);driver_heartbeat();assert(!recover_driver_output());
 reset();pros::c::read_error=true;pros::clock=3000;monitor_once(nullptr);assert(owner==Owner::none&&faulted);pros::c::read_error=false;driver_heartbeat();assert(recover_driver_output());
 reset();pros::c::transient_reads=1;driver_entry_under_test();assert(owner==Owner::driver&&!faulted&&pros::clock==1020);reset();pros::c::read_error=true;assert(!begin_driver()&&faulted&&owner==Owner::none&&pros::clock==1000);
 reset();pros::c::temperature=65;assert(!begin_driver());reset();pros::c::current=2501;assert(!begin_driver());
 assert(continuity::mechanism_safe(0,30,500,true));assert(continuity::mechanism_safe(4,30,2000,true));for(unsigned bits:{1u,2u,8u,16u})assert(!continuity::mechanism_safe(bits,30,500,true));assert(!continuity::mechanism_safe(0,50,500,true));assert(!continuity::mechanism_safe(0,30,2501,true));assert(!continuity::mechanism_safe(0,NAN,500,true));assert(!continuity::mechanism_safe(0,30,500,false));
 reset();hw::left.fail_nonzero=true;unsigned recoveries=0,iterations=0;bool armed=true,previous_r1=true,previous_down=true,arcade_fallback=false;struct Reset{unsigned calls=0;void reset(){++calls;}bool coast(){return false;}}policy,heading;
 for(unsigned i=0;i<10;++i){++iterations;driver_heartbeat();DriveOutput output{1000,1000,true};
#include "driver_recovery_branch.hpp"
 }
 assert(iterations==4&&recoveries==3&&!armed&&!previous_r1&&!previous_down&&policy.calls==3&&heading.calls==3&&hw::left.command==0&&hw::right.command==0);
 reset();pros::c::faults[2]=2;assert(!begin_driver());recoveries=0;iterations=0;armed=previous_r1=previous_down=true;
 for(unsigned i=0;i<15;++i){if(owner==Owner::driver&&!faulted)break;++iterations;driver_heartbeat();if(i>=5)pros::c::faults[2]=0;hw::controller.y=i<7?50:0;DriveOutput output{1000,1000,true};
#include "driver_recovery_branch.hpp"
 }
 assert(iterations>=8&&owner==Owner::driver&&!faulted&&recoveries==0&&!hw::left.nonzero&&!hw::right.nonzero);
 reset();pros::c::faults[2]=2;assert(!begin_driver());pros::c::faults[2]=0;pros::delay_hook=[](unsigned){hw::controller.y=25;};assert(!recover_driver_output()&&owner==Owner::none&&faulted&&!hw::left.nonzero&&!hw::right.nonzero);pros::delay_hook={};hw::controller.y=0;driver_heartbeat();assert(recover_driver_output());

 reset();mechanism_mutex.deny=true;pros::delay_hook=[](unsigned){assert(!transition_mutex.owned);};monitor_once(nullptr);assert(owner==Owner::driver&&!faulted);reset();
 reset();driver_mechanism_session=false;mechanism_hw.lift_zero=false;assert(!driver_mechanisms({},false,true));assert(mechanism_hw.lift_attempts==1&&mechanism_hw.toggle_attempts==1);
 reset();mechanism_mutex.deny=true;assert(!geometryValid(0,0)&&owner==Owner::driver&&!faulted&&!stop_pending);mechanism_mutex.deny=false;assert(geometryValid(0,0));reset();
 // A transient drive sample stops power but retains the driver period and waits for neutral.
 reset();pros::c::transient_reads=1;pros::clock=6000;driver_heartbeat();monitor_once(nullptr);assert(owner==Owner::driver&&!faulted&&driver_read_hold);assert(driver_output({5000,5000,true},false)&&hw::left.command==0&&hw::right.command==0);assert(!resume_driver_telemetry(false));assert(resume_driver_telemetry(true)&&!driver_read_hold);assert(driver_output({1000,1000,true},false));
 reset();pros::c::read_error=true;pros::clock=7000;driver_heartbeat();monitor_once(nullptr);assert(owner==Owner::none&&faulted); // persistent unknown authority stops
 for(int p:{2,3})for(unsigned f:{2u,6u}){reset();pros::c::faults[p]=f;assert(!begin_driver());assert(motor_health::active(p));pros::c::faults[p]=0;assert(begin_driver()&&!motor_health::active(p));reset();pros::autonomous=true;pros::c::faults[p]=f;assert(!begin_autonomous(false)&&owner==Owner::none&&hw::left.nonzero==0&&hw::right.nonzero==0);}
 reset();driver_read_hold=true;pros::autonomous=true;assert(begin_autonomous(false)&&owner==Owner::autonomous&&!driver_read_hold);reset();pros::autonomous=true;pros::c::read_error=true;assert(!begin_autonomous(false));
 reset();assert(quarantine_driver_mechanisms());assert(driver_isolated_toggle({.b=true},true)&&mechanism_hw.last_toggle==127);motor_health::danger(19,2,true);assert(driver_isolated_toggle({.b=true},true)&&mechanism_hw.last_toggle==0);reset();assert(quarantine_driver_mechanisms());pros::autonomous=true;assert(driver_isolated_toggle({.b=true},true)&&mechanism_hw.last_toggle==0);
 reset();assert(quarantine_driver_mechanisms());mechanism_hw.lift_zero=false;assert(!driver_isolated_toggle({.b=true},true)&&owner==Owner::none&&faulted);
 motor_health::ReadBudget budget;assert(budget.take(0)&&budget.take(1)&&budget.take(2)&&!budget.take(3)&&budget.take(1002));
 reset();hw::left.hook=[](){motor_health::danger(2,6,true);};assert(!driver_output({5000,5000,true},false)&&hw::right.nonzero==0&&owner==Owner::none&&faulted);
 reset();pros::c::faults[2]=6;pros::c::faults[3]=2;assert(!begin_driver()&&owner==Owner::none&&hw::left.nonzero==0&&hw::right.nonzero==0);reset();pros::c::faults[6]=2;pros::c::faults[3]=6;pros::autonomous=true;assert(!begin_autonomous(false)&&owner==Owner::none);
 continuity::Ledger log;log.note(continuity::Code::heartbeat,0xfffffff0u,continuity::Effect::global);log.note(continuity::Code::heartbeat,5,continuity::Effect::global);auto e=log.latest(10);assert(e.first==0xfffffff0u&&e.last==5&&e.count==2&&e.duration==26);log.recovery(e.code,false);log.recovery(e.code,true);log.resolve(e.code,15);e=log.latest(20);assert(!e.active&&e.duration==31&&e.recoveries==2&&e.accepted==1);
 log.note(continuity::Code::drive_electrical,30,continuity::Effect::global,2);log.note(continuity::Code::mode,40,continuity::Effect::milestone);assert(log.latest(50).code==continuity::Code::drive_electrical&&log.latest(50).detail==2);log.resolve_global(50);assert(log.latest(51).code==continuity::Code::mode);
 std::puts("PASS actual runtime fault injection: locks, failed/partial motor writes, verified stop/recovery, heartbeat/A/controller/mode, quarantine, isolation, retained ledger/wrap");
}