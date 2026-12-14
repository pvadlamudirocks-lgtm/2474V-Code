#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <functional>
#include <cstdint>
struct Stop{};
namespace pros {using task_t=void*;inline unsigned ms=0,status=0;inline std::function<void()> tick;void delay(unsigned n){ms+=n;if(tick)tick();}unsigned millis(){return ms;}struct Task{template<class...T>Task(T...){}operator task_t()const{return reinterpret_cast<void*>(1);}};namespace competition{unsigned get_status(){return status;}bool is_disabled(){return status&1;}bool is_autonomous(){return status&2;}bool is_connected(){return status&4;}bool is_field_control(){return (status&12)==12;}bool is_competition_switch(){return (status&12)==4;}};}
namespace telemetry {inline unsigned captures=0,ends=0;int printf(const char*,...){return 0;}void begin_auton_capture(){++captures;}void end_auton_capture(){++ends;}}
namespace robot {inline unsigned runs=0,stops=0,prepares=0;inline bool safe=true;void run_driver(){++runs;}void disable_robot(){++stops;}void initialize_robot(){}bool prepare_new_autonomous_period(){++prepares;return safe;}const char* stop_reason(){return "ready";}bool sensors_healthy(){return true;}namespace continuity{enum class Code{task_competition};enum class Effect{global};struct Ledger{void note(Code,unsigned,Effect){}}ledger;}}
namespace autons {inline unsigned runs=0;bool scoring_calibration_mode(){return false;}bool passive_offset_mode(){return false;}void start_passive_offset_recorder(){}void run_selected(){++runs;}}
#include "main_under_test.hpp"
void reset(unsigned status){pros::status=status;pros::ms=0;pros::tick={};request=0;auton_callbacks=0;last_auton_status=256;robot::runs=robot::stops=robot::prepares=autons::runs=0;telemetry::captures=telemetry::ends=0;robot::safe=true;}
void service(unsigned count,std::function<void(unsigned)> change={}){unsigned n=0;pros::tick=[&](){if(++n>=count)throw Stop{};if(change)change(n);};try{competition_service(nullptr);}catch(Stop&){}pros::tick={};}
int main(){
 reset(0);post(Mode::driver);service(3);assert(robot::runs==1&&autons::runs==0&&auton_callbacks==0);
 for(unsigned s:{2u,6u,14u}){reset(s);post(Mode::autonomous);service(5);assert(autons::runs==1&&robot::prepares==1&&robot::runs==0);assert(telemetry::captures==1&&telemetry::ends==1);}
 reset(3);post(Mode::autonomous);service(4);assert(!autons::runs);
 reset(0);post(Mode::autonomous);service(4);assert(!autons::runs&&!robot::runs);
 reset(0);post(Mode::autonomous);service(6,[](unsigned n){if(n==2)pros::status=2;});assert(autons::runs==1); // request arrives before live status
 reset(3);post(Mode::autonomous);service(6,[](unsigned n){if(n==2)pros::status=2;});assert(autons::runs==1); // disabled initialization interval precedes real enable
 reset(2);service(5);assert(autons::runs==1&&auton_callbacks==0); // genuine live-mode fallback only
 reset(2);post(Mode::autonomous);service(5,[](unsigned){post(Mode::autonomous);});assert(autons::runs==1);
 reset(2);post(Mode::autonomous);service(7,[](unsigned n){if(n==1){pros::status=3;post(Mode::disabled);}if(n==2){pros::status=2;post(Mode::autonomous);}});assert(autons::runs==2&&robot::stops>=1); // disabled can retain AUTON bit
 reset(14);post(Mode::autonomous);service(5,[](unsigned n){if(n==1){pros::status=0;post(Mode::driver);}});assert(autons::runs==1&&robot::runs==1);
 reset(0);post(Mode::autonomous);post(Mode::driver);service(4);assert(!autons::runs&&robot::runs==1);
 reset(2);robot::safe=false;post(Mode::autonomous);service(5);assert(!autons::runs&&robot::prepares==1);
 reset(2);pros::tick=[](){throw Stop{};};try{autonomous();}catch(Stop&){}assert(auton_callbacks==1&&last_auton_status==2);pros::tick={};service(4);assert(autons::runs==1);
 puts("PASS actual main dispatch: Timed Run/switch/field, disabled, driver veto, live signal fallback, duplicate/stale callbacks, retained AUTON disable, entry rejection, callback and driver transition");
}
