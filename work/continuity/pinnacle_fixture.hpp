#include "pinnacle_offline.hpp"
#include "pinnacle_config.hpp"
#include "pinnacle_authoring.hpp"
#include "native_stationarity.hpp"
#include <cassert>
#include <cstdio>
#include <vector>
#include <string>
using namespace robot::pinnacle;
int checks=0;
#define CHECK(x) do{++checks;if(!(x)){std::printf("FAIL line %d: %s\n",__LINE__,#x);std::fflush(stdout);std::abort();}}while(0)
bool near(double a,double b){return std::abs(a-b)<.001;}
struct Fake:Port{
 unsigned t=0,started=0,last_claw_at=0,min_claw_gap=100000;int closes=0;int begin_count=0,finish_count=0,opens=0,moves=0,lifts=0,stop_count=0;
 bool fail_service=false,clear=true,bad_stop=false,bad_heading=false,bad_lift=false,reject_open=false;
 bool drift=false,active=false,bad_range=false,near_range=false,loss_after_raise=false,fail_begin=false;Pose pose{},from{},target{};double z=0;std::string failure;
 bool begin()override{++begin_count;return !fail_begin;}unsigned now()override{return t;}void delay10()override{t+=10;}
 bool service(robot::auton::Sample& s)override{
  if(fail_service)return false;
  if(active){double f=std::min(1.,double(t-started)/300.);pose={float(from.x+(target.x-from.x)*f),float(from.y+(target.y-from.y)*f),target.heading};if(f>=1)active=false;}
  if(drift&&moves==2)pose.x=5;
  if(loss_after_raise&&moves==3&&z==10)pose.x=5;
  s={pose,bad_lift?z+10:z,true,true,active};if(bad_heading&&opens==0)s.pose.heading+=10;
  return true;
 }
 bool setPose(Pose p)override{pose=p;return true;}
 bool claw(bool open,Pose={})override{CHECK(!open);++closes;last_claw_at=t;return true;}
 bool motion(const robot::auton::Command& c)override{min_claw_gap=std::min(min_claw_gap,t-last_claw_at);from=pose;target=c.target;started=t;active=true;++moves;return true;}
 bool lift(double d,unsigned)override{min_claw_gap=std::min(min_claw_gap,t-last_claw_at);z=d;++lifts;return true;}
 void finish(const char* e)override{++finish_count;active=false;failure=e?e:"";}
 bool stationary()override{return !active&&!bad_stop;}
 bool openAt(Pose,double,double,double,double)override{if(reject_open)return false;++opens;last_claw_at=t;return true;}
 bool closeAt(Pose p,double lift,double xy,double h,double lt)override{++closes;last_claw_at=t;return stationary()&&std::hypot(pose.x-p.x,pose.y-p.y)<=xy&&std::abs(headingError(pose.heading,p.heading))<=h&&std::abs(z-lift)<=lt;}
 bool loaderClear()override{min_claw_gap=std::min(min_claw_gap,t-last_claw_at);return clear;}
 bool checkpoint(const Stage&,const robot::auton::Sample&)override{return true;}
 Range range(int)override{return {near_range?254:500,63,50,0,t,true,!bad_range};}
 bool geometryValid(int,double)override{return true;}
 void stopMotion()override{active=false;++stop_count;}
};
Stage action(Action a,Pose at={},double z=0){Stage s;s.action=a;s.target=at;s.lift=z;s.timeout=1000;s.claw_dwell_ms=100;return s;}
Stage move(Pose from,Pose to){auto s=action(Action::move,to);s.from=from;s.speed=20;s.corridor=.5;s.clearance=0;s.reverse=to.y<from.y;return s;}
std::vector<Stage> stages(){return {
 action(Action::close),action(Action::lift,{},10),action(Action::score_open,{},10),
 move({0,0,0},{0,-4,0}),action(Action::lift,{},0),
 action(Action::collection_open,{0,-4,0},0),action(Action::close,{0,-4,0},0),action(Action::loader_handoff),
 move({0,-4,0},{0,-8,0}),action(Action::lift,{},10),move({0,-8,0},{0,0,0}),action(Action::score_open,{},10)};}
Plan plan(std::vector<Stage>& ss){Plan p;p.qualified=p.frame_verified=true;p.start={0,0,0};p.stages=ss.data();p.count=ss.size();p.xy_tolerance=.5;p.heading_tolerance=1;p.lift_tolerance=2;
 p.goal_retreat_before_lower=p.goal_retreat_before_turn=p.extraction_before_raise=p.extraction_before_turn=3;
 p.preload=p.stack={1,10,10};p.collection_lift=p.safe_retreat_lift=0;return p;}
