#include "pinnacle_offline.hpp"
#include <cassert>
#include <cstdio>
#include <vector>
#include <string>
using namespace robot::pinnacle;
using robot::auton::Command;
using robot::auton::Sample;
int checks=0;
#define CHECK(x) do{++checks;if(!(x)){std::printf("FAIL line %d: %s\n",__LINE__,#x);return 1;}}while(0)
// Scripted pose samples; this is an executor contract test, not a LemLib dynamics model.
struct Fake final:Port {
 unsigned t=0,started=0,called=0,lifts=0,lift_at=0;double z=0,pending_z=0;unsigned lift_delay=0,lift_timeout=0;bool lift_pending=false;Pose pos{};
 bool active=false,coast=false,coast_on_return=false,never_motion=false,lose_service=false;
 std::vector<Pose> trace;std::vector<Command> commands;
 bool begin()override{return true;}unsigned now()override{return t;}void delay10()override{t+=10;}
 bool service(Sample& s)override{
  if(lose_service)return false;
  if(active){unsigned i=(t-started)/20;if(i>=trace.size()){active=false;coast=coast_on_return;pos=trace.back();}else pos=trace[i];}
  if(lift_pending&&t-lift_at>=lift_delay){z=pending_z;lift_pending=false;}
  s={pos,z,!lift_pending,true,active&&!never_motion};return true;
 }
 bool setPose(Pose p)override{pos=p;return true;}
 bool claw(bool,Pose)override{return false;}
 bool motion(const Command& c)override{commands.push_back(c);++called;started=t;active=true;coast=false;return true;}
 bool lift(double target,unsigned timeout)override{pending_z=target;lift_pending=lift_delay!=0;if(!lift_pending)z=target;++lifts;lift_at=t;lift_timeout=timeout;return true;}
 void finish(const char*)override{active=false;coast=false;}
 bool stationary()override{return !active&&!coast;}
 bool openAt(Pose,double,double,double,double)override{return false;}
 bool loaderClear()override{return false;}
 bool checkpoint(const Stage&,const Sample&)override{return false;}
 Range range(int)override{return {};}
 bool geometryValid(int,double)override{return false;}
 void stopMotion()override{active=false;}
};
int main(){
 Pose path[]={{0,0,0},{2,3,30},{4,4,45},{8,4,90}};
 Region region{true,-1,9,-1,5,45,90};
 Region liftRegion{true,3,9,3,5,65,70};
 Stage s;s.action=Action::navigate;s.from=path[0];s.target=path[3];s.timeout=1000;
 auto& n=s.navigation;n.qualified=true;n.path=path;n.path_count=4;n.path_width=.75;n.entry_tolerance=.75;n.regions=&region;n.region_count=1;
 n.motion={.forwards=true,.horizontalDrift=8,.lead=.6f,.maxSpeed=50};
 n.entry_lift=0;n.lift_target=10;n.lift=LiftTravel::raise;n.lift_timeout_ms=1000;n.trigger_progress=.4;n.lift_regions=&liftRegion;n.lift_region_count=1;
 Plan p;p.deadline=15000;p.xy_tolerance=.5;p.heading_tolerance=1;p.lift_tolerance=2;p.stable_ms=200;
 CHECK(!validateNavigation(s));
 CHECK(!pathProgress(path,4,{40,40,0},.75).valid);
 CHECK(pathProgress(path,4,path[3],.75).fraction==1);
 Fake f;f.trace={path[0],path[1],path[2],path[3]};NavigationState state{};
 CHECK(!navigate(s,p,f,0,state,false,{},false,{}));CHECK(f.called==1&&f.lifts==1&&f.z==10&&f.lift_at>=40);CHECK(f.commands[0].kind==robot::auton::Kind::pose&&f.commands[0].pose.forwards);
 CHECK(f.t>=280); // includes final stable dwell
 Fake lost;lost.trace={path[0],path[1],path[2],{4,7,45},path[3]};state={};
 CHECK(std::string(navigate(s,p,lost,0,state,false,{},false,{}))=="navigation qualified region/path lost");CHECK(lost.lifts==1);
 Fake blocked;blocked.trace=f.trace;state={};p.goal_retreat_before_turn=3;p.goal_retreat_before_lower=3;
 CHECK(std::string(navigate(s,p,blocked,0,state,true,path[0],false,{}))=="current goal clearance before curved navigation");CHECK(blocked.called==0);
 // Explicit synthetic surveyed clearance region permits lowering during reverse curve.
 auto lower=s;lower.navigation.lift=LiftTravel::lower;lower.navigation.entry_lift=10;lower.navigation.lift_target=0;lower.navigation.motion.forwards=false;lower.goal_clear_region=region;
 Fake l;l.z=10;l.trace=f.trace;state={};CHECK(!navigate(lower,p,l,0,state,true,{},false,{}));CHECK(l.lifts==1&&l.z==0&&!l.commands[0].pose.forwards);
 auto invalid=s;invalid.navigation.lift_regions=nullptr;CHECK(validateNavigation(invalid));
 invalid=s;invalid.navigation.motion.minSpeed=15;CHECK(validateNavigation(invalid));
 // A hold-lift chained path avoids a stationary dwell between compatible segments.
 Pose aPath[]={{0,0,0},{0,5,0}};Pose bPath[]={{0,5,0},{0,10,0}};
 Region straight{true,-1,1,-1,11,0,2};
 Stage a=s;a.from=aPath[0];a.target=aPath[1];auto& an=a.navigation;an.path=aPath;an.path_count=2;an.regions=&straight;an.lift=LiftTravel::hold;an.entry_lift=an.lift_target=0;an.chain=true;an.motion.minSpeed=20;an.motion.earlyExitRange=.75f;
 Stage b=a;b.from=bPath[0];b.target=bPath[1];b.navigation.path=bPath;b.navigation.chain=false;b.navigation.motion.minSpeed=0;b.navigation.motion.earlyExitRange=0;
 CHECK(chainCompatible(a,b,.5,1));auto opposite=b;opposite.navigation.motion.forwards=false;CHECK(!chainCompatible(a,opposite,.5,1));
 Fake c;c.trace={{0,0,0},{0,3,0},{0,4.5,0}};c.coast_on_return=true;state={};CHECK(!navigate(a,p,c,0,state,false,{},false,{}));CHECK(state.incoming_chain&&!c.stationary()&&c.t<200);
 c.trace={{0,4.5,0},{0,7,0},{0,10,0}};c.coast_on_return=false;auto start=c.t;CHECK(!navigate(b,p,c,0,state,false,{},false,{}));CHECK(c.called==2&&!state.incoming_chain&&c.t-start>=200);
 // Independent lift budget spans two chained segments; lift target must not be reissued.
 auto ra=a,rb=b;ra.timeout=100;rb.timeout=800;
 for(auto* stage:{&ra,&rb}){auto& v=stage->navigation;v.lift=LiftTravel::raise;v.entry_lift=0;v.lift_target=10;v.trigger_progress=.2;v.lift_regions=&straight;v.lift_region_count=1;v.lift_timeout_ms=400;}
 CHECK(chainCompatible(ra,rb,.5,1));
 Fake delayed;delayed.lift_delay=150;delayed.trace={{0,0,0},{0,3,0},{0,4.5,0}};delayed.coast_on_return=true;state={};
 CHECK(!navigate(ra,p,delayed,0,state,false,{},false,{}));CHECK(state.lift_running&&delayed.lift_pending&&delayed.lift_timeout==400&&delayed.lifts==1);
 delayed.trace={{0,4.5,0},{0,7,0},{0,10,0}};delayed.coast_on_return=false;
 CHECK(!navigate(rb,p,delayed,0,state,false,{},false,{}));CHECK(delayed.lifts==1&&delayed.z==10&&!state.incoming_chain);
 auto missing=ra;missing.navigation.lift_timeout_ms=0;CHECK(validateNavigation(missing));
 Fake expired;expired.lift_delay=1000;expired.trace={{0,0,0},{0,3,0},{0,4.5,0}};state={};
 CHECK(!navigate(ra,p,expired,0,state,false,{},false,{}));expired.trace={{0,4.5,0},{0,7,0},{0,10,0}};
 CHECK(std::string(navigate(rb,p,expired,0,state,false,{},false,{}))=="concurrent lift deadline");CHECK(expired.lifts==1);
 CHECK(authorizedMode(NativeAuthorization::diagnostic,true,false,{true,true,false,true,false}));CHECK(!authorizedMode(NativeAuthorization::field,true,false,{true,false,true,true,false}));
 std::printf("PASS Pinnacle navigation checks=%d (scripted feedback only)\n",checks);
}
