#include <cassert>
#include <cstdio>
#include <cstdarg>
#include <functional>
#include <string>
#include <vector>
#include <iostream>
#include <limits>
#include "v8_lift_service.hpp"
#include "practice_final_approach.hpp"
#include "transit_policy.hpp"
#include "odometry_requirements.hpp"
namespace telemetry {
inline std::vector<std::string> rows;
int printf(const char* f,...){char b[1024];va_list a;va_start(a,f);int n=vsnprintf(b,sizeof(b),f,a);va_end(a);assert(n>=0&&n<320);rows.emplace_back(b);return n;}
}
namespace robot::auton {
struct NativePort {
 unsigned clock=0;bool stationary=true,valid=true;Sample sample{{0,0,0},0,true,true,false};
 std::function<void(unsigned)> step;
 unsigned now(){return clock;}
 bool service(Sample& s){s=sample;return valid;}
 bool pinnacleStationary(){return stationary;}
 bool practiceLineOutput(int,int){return true;}
 void delay10(){clock+=10;if(step)step(clock);}
};
class Routine {public:struct State;State& s_;explicit Routine(State& s):s_(s){}bool ok()const;bool verifyTransit(Pose,bool=false);
 bool waitForLift(){return false;}
 bool turnToHeading(float,unsigned,TurnToHeadingParams={}){return false;}
 bool moveToPoint(float,float,unsigned,MoveToPointParams={}){return false;}};
#include "state.hpp"
bool Routine::ok()const{return !s_.failure;}
#include "transit.hpp"
}
int main(){
 using namespace robot::mechanisms;using namespace robot::mechanisms::lift_tolerances;
 for(bool practice:{false,true})for(double target:{0.,38.41,89.12,119.79,288.72,305.16})for(int i=-1000;i<=1000;++i){
  double p=target+i*.05;
  double tol=practice&&std::abs(target-119.79)<.001?12:practice&&std::abs(target-288.72)<.001?20:practice&&target==0?10:4;
  bool expected=std::abs(target-p)<=tol&&(!(practice&&target==119.79)||p>=115)&&(!(practice&&target==288.72)||p>=268.72);
  assert(settling(target,practice).accepts(target,p)==expected);
 }
 assert(!settling(119.79,true).accepts(119.79,114.99));
 assert(!settling(288.72,true).accepts(288.72,268.71));
 assert(scoring(89.12,93.12)&&!scoring(89.12,93.121));
 assert(!scoring(288.72,280));assert(!scoring(0,std::numeric_limits<double>::quiet_NaN()));
 // Real lower controller must still dwell 200ms and reject drift below existing floors.
 LiftControl lift(4,true);assert(lift.establish_home(0,0));assert(lift.target(288.72,4000,Finish::hold,true,0,0));
 for(unsigned t=10;t<=210;t+=10)lift.update(280,t);
 assert(lift.status().settled);lift.update(268.71,220);assert(!lift.status().settled);
 robot::auton::V8LiftService v(false,true,false,true);
 assert(v.settleTolerance(89.12)==4&&v.settleTolerance(288.72)==20&&!v.settleAccepted(288.72,268.71));
 using namespace robot::auton;
 assert(stagingTransitAccepted({1.4f,0,7.5f},{0,0,0}));
 assert(!finalApproachAccepted({1.4f,0,7.5f},{0,0,0}));
 auto run=[](Pose pose,bool valid=true,bool stationary=true,unsigned deadline=15000){NativePort p;p.sample.pose=pose;p.valid=valid;p.stationary=stationary;Routine::State s{p,0,deadline};Routine r(s);return r.verifyTransit({0,0,0});};
 assert(run({1.4f,0,7.5f}));assert(!run({1.8f,0,0}));assert(!run({0,0,8.01f}));
 assert(!run({0,0,0},false));assert(!run({0,0,0},true,false));assert(!run({0,0,0},true,true,0));
 NativePort wallport;wallport.sample.pose={.057f,5.593f,1.15f};Routine::State wallstate{wallport,0,15000};Routine wallroutine(wallstate);
 assert(std::hypot(.057,5.593-4.5)>1.0&&wallroutine.verifyTransit({0,4.5,0},false));
 NativePort p;p.sample.pose={1.7f,0,0};p.step=[&](unsigned t){if(t==100)p.sample.pose={1.4f,0,0};};
 Routine::State s{p,0,15000};Routine r(s);assert(r.verifyTransit({0,0,0}));assert(p.clock==100);
 NativePort q;q.sample.pose={1.7f,0,0};Routine::State qs{q,0,15000};Routine qr(qs);assert(!qr.verifyTransit({0,0,0}));assert(q.clock==200);
 unsigned failures=0;for(auto& line:telemetry::rows)if(line.find("SIMPLE OP FAIL")==0)++failures;assert(failures>0);
 // Actual nested operation scopes retain IDs/parents and restore caller context.
 NativePort trace;Routine::State ts{trace,0,15000};
 {Routine::State::Operation a{ts,"outer"};{Routine::State::Operation b{ts,"inner"};trace.clock=42;assert(ts.active_operation==2);}assert(ts.active_operation==1);}
 assert(ts.active_operation==0&&ts.operation_sequence==2);
 struct Wheel{};Wheel wheel,other;struct Sensors{Wheel *vertical1,*vertical2,*horizontal1,*horizontal2;};
 assert(!robot::odometry_requirements::uses(Sensors{&other,nullptr,nullptr,nullptr},&wheel));
 assert(robot::odometry_requirements::uses(Sensors{&other,nullptr,&wheel,nullptr},&wheel));
 std::cout<<"PASS Batch2A: 24012 lift-envelope comparisons, real dwell/floors, strict scoring, bounded actual transit/re-observation/failures, nested bounded operation logs, sensor wiring policy\n";
}
