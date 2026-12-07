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
