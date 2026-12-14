#include "fast_preload_path.hpp"
#include "practice_continuity.hpp"
#include "v8_lift_service.hpp"
#include <cassert>
#include <cstring>
#include <cstdio>
#include <cstdarg>
#include <vector>
#include <string>
#include <iostream>
#include <functional>
namespace telemetry {inline std::vector<std::string> rows;int printf(const char* f,...){char b[1024];va_list a;va_start(a,f);int n=vsnprintf(b,sizeof(b),f,a);va_end(a);assert(n>=0&&n<320);rows.emplace_back(b);return n;}}
namespace pros::competition {inline bool field=false;bool is_field_control(){return field;}}
namespace robot::auton {
struct NativePort {
 unsigned clock=0;Sample sample{{0,0,0},0,true,true,false};int left=0,right=0;bool valid=true,write_ok=true,stationary=true,raise=true;
 unsigned lift_at=0,nonzero=0,zeros=0;std::function<void(unsigned)> step;
 unsigned now(){return clock;}
 bool service(Sample& s){s=sample;return valid;}
 bool pinnacleStationary(){return stationary;}
 bool lift(double target,unsigned){lift_at=clock;if(raise){sample.lift=target;sample.settled=true;}return true;}
 bool practiceLineOutput(int l,int r){assert(std::abs(l)<=45&&std::abs(r)<=45);left=l;right=r;if(l||r)++nonzero;else ++zeros;return write_ok;}
 void delay10(){clock+=10;if(step)step(clock);}
};
class Routine {public:struct State;State& s_;Routine(State& s):s_(s){}bool ok()const;bool liftTo(double,unsigned);bool fastPreload(Pose,Pose,Pose,Pose,double,unsigned);};
#include "state.hpp"
bool Routine::ok()const{return !s_.failure;}
#include "lift.hpp"
#include "fast.hpp"
}
using namespace robot::auton;
const Pose origin{},wall{0,4.5,0},stage{-7.671,15.701,271.5},score{-13.747,15.801,271.5};
FastPreloadPath path(){return {origin,wall,stage,score};}
int main(){
 auto p=path();assert(p.valid);assert(RollingApproach::distance(p.path[8],wall)<.001);assert(RollingApproach::distance(p.path[48],stage)<.001);assert(RollingApproach::distance(p.path[64],score)<.001);
 for(unsigned i=0;i<=8;++i)assert(p.path[i].x==0&&p.path[i].y<=4.5);
 for(unsigned i=9;i<=48;++i){assert(p.path[i].x<=p.path[i-1].x&&p.path[i].y>=p.path[i-1].y);assert(p.path[i].y>=4.5);}
 auto o=p.output({0,4.4,0},score,false);assert(o.valid&&o.left==o.right&&o.left>0&&!p.wallComplete);
 o=p.output(wall,score,false);assert(o.valid&&o.left!=0&&o.right!=0&&p.wallComplete); // no zero at join
 p=path();assert(!p.output({1.1f,1,0},score,false).valid);
 p=path();p.wallComplete=true;p.progress=8;assert(!p.output({-1.333f,12.959f,328.88f},score,true).arrived);assert(!p.finalLine);
 p=path();p.wallComplete=true;p.progress=8;assert(!p.output({-6.115f,12.295f,271.69f},score,true).arrived);
 p=path();p.wallComplete=true;p.progress=46;o=p.output(stage,score,false);assert(!o.valid&&!p.finalLine);
 p=path();p.wallComplete=true;p.progress=46;o=p.output(stage,score,true);assert(o.valid&&p.finalLine&&o.left!=0&&o.right!=0);
 assert(!finalApproachAccepted({score.x+2,score.y,score.heading},score));
 // Actual runner, prescribed path observations. It must not stop at either noncontact join.
 NativePort hw;Routine::State st{hw,0,15000};Routine route(st);auto ideal=path();bool wall_zero=false,line_zero=false;
 hw.step=[&](unsigned t){unsigned i=std::min(64u,t/20);hw.sample.pose=ideal.path[i];if(i<=8)hw.sample.pose.heading=0;else if(i>=48)hw.sample.pose.heading=score.heading;else {auto a=ideal.path[i],b=ideal.path[i+1];hw.sample.pose.heading=std::atan2(b.x-a.x,b.y-a.y)*57.29577951f;}
  if(i==8)wall_zero=hw.left==0&&hw.right==0;if(i==48)line_zero=hw.left==0&&hw.right==0;
 };
 bool result=route.fastPreload(origin,wall,stage,score,119.79,3500);
 if(!result){std::cerr<<"runner failure "<<(st.failure?st.failure:"none")<<" at "<<hw.clock<<"\n";return 2;}
 assert(!wall_zero&&!line_zero&&hw.lift_at>=160&&hw.nonzero>0&&hw.zeros>0);
 // Actual runner must stop at the approach gate if lift cannot establish clearance.
 NativePort late;late.raise=false;auto feed=[&](NativePort& port,unsigned t){unsigned i=std::min(64u,t/20);port.sample.pose=ideal.path[i];if(i<=8)port.sample.pose.heading=0;else if(i>=48)port.sample.pose.heading=score.heading;else{auto a=ideal.path[i],b=ideal.path[i+1];port.sample.pose.heading=std::atan2(b.x-a.x,b.y-a.y)*57.29577951f;}};
 late.step=[&](unsigned t){feed(late,t);};Routine::State ls{late,0,15000};Routine lr(ls);assert(!lr.fastPreload(origin,wall,stage,score,119.79,3500)&&late.zeros>0);
 NativePort lost;lost.step=[&](unsigned t){feed(lost,t);if(t>=1000)lost.sample.lift=0;};Routine::State losts{lost,0,15000};Routine lostr(losts);assert(!lostr.fastPreload(origin,wall,stage,score,119.79,3500)&&lost.zeros>0);
 // Reference model of the source-confirmed close/minSpeed branch (not ARM execution).
 auto side=[](Pose actual,bool close){const double h=(90.-stage.heading)*3.141592653589793/180.;const double d=RollingApproach::distance(actual,stage);Pose carrot=close?stage:Pose{float(stage.x-std::cos(h)*.60*d),float(stage.y-std::sin(h)*.60*d),0};
  auto test=[&](Pose p){return (p.y-stage.y)*-std::sin(h)<=(p.x-stage.x)*std::cos(h)+.35;};return test(actual)==test(carrot);};
 assert(side(wall,false)&&!side({-1.333f,12.959f,328.88f},true));
 assert(RollingApproach::distance({-1.333f,12.959f,328.88f},stage)<7.5);
 // Field rejection and health/write/deadline failures do not report successful capture.
 pros::competition::field=true;NativePort f;Routine::State fs{f,0,15000};Routine fr(fs);assert(!fr.fastPreload(origin,wall,stage,score,119.79,3500)&&f.nonzero==0);pros::competition::field=false;
 for(unsigned failure:{0u,1u,2u}){NativePort x;Routine::State xs{x,0,failure==2?0u:15000u};Routine xr(xs);if(failure==0)x.valid=false;if(failure==1)x.write_ok=false;assert(!xr.fastPreload(origin,wall,stage,score,119.79,3500));}
 std::cout<<"PASS actual fast runner: wall/curve/final chaining, lift gate, strict finish, field/health/write/deadline rejection; geometry and B2B endpoints\n";
}
