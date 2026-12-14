#include <cassert>
#include <iostream>
#include "school_route_under_test.hpp"
bool near(double a,double b){return std::abs(a-b)<.002;}
unsigned count(const char* kind){unsigned n=0;for(auto& e:route_test::events)if(e.kind==kind)++n;return n;}
bool lift(double p){for(auto& e:route_test::events)if(e.kind=="lift"&&near(e.lift,p))return true;return false;}
bool point(double x,double y){for(auto& e:route_test::events)if((e.kind=="point"||e.kind=="pose"||e.kind=="pickup")&&near(e.pose.x,x)&&near(e.pose.y,y))return true;return false;}
int main(){using namespace route_test;
 robot::auton::Routine r;
 t62_school::preloadFallback(r);
 assert(count("open")==1&&count("close")==0);
 assert(lift(119.79)&&lift(38.41)&&point(-13.747,15.801)&&point(-8.249,15.657));
 assert(!point(-18.300,30.450)&&!lift(288.72));
 assert(events.back().kind=="retreat");
 bool strict_exit=false;for(auto& e:events)if(e.kind=="verify"&&near(e.pose.x,0)&&near(e.pose.y,4.5))strict_exit=true;
 assert(strict_exit); // default match fallback remains untouched
 for(auto& e:events)if(e.kind=="open")assert(near(e.pose.x,-13.747)&&near(e.pose.y,15.801)&&near(e.pose.heading,271.5)&&near(e.lift,38.41));
 events.clear();t62_school::oneStackCandidate(r);
 assert(count("open")==2&&count("close")==1);
 assert(point(-18.300,30.450)&&point(-19.783,22.385));
 assert(lift(288.72)&&lift(89.12));assert(!point(-38.752,17.331)&&!lift(403.95));
 assert(events.back().kind=="retreat");
 // The aggressive development branch alone uses transit acceptance at wall exit.
 bool wall_transit=false,wall_strict=false,pickup_strict=false,preload_strict=false,score_strict=false;
 for(auto& e:events){
  if(near(e.pose.x,0)&&near(e.pose.y,4.5)){wall_transit|=e.kind=="transit";wall_strict|=e.kind=="verify";}
  if(e.kind=="verify"&&near(e.pose.x,-18.300)&&near(e.pose.y,30.450))pickup_strict=true;
  if(e.kind=="verify"&&near(e.pose.x,-13.747)&&near(e.pose.y,15.801))preload_strict=true;
  if(e.kind=="verify"&&near(e.pose.x,-19.783)&&near(e.pose.y,22.385))score_strict=true;
 }
 assert(wall_transit&&!wall_strict&&pickup_strict&&preload_strict&&score_strict);
 events.clear();t62_school::routeStage(r,1);assert(count("open")==0);
 events.clear();t62_school::routeStage(r,4);assert(events.empty());
 events.clear();reject=true;t62_school::preloadFallback(r);assert(count("open")==0);reject=false;
 events.clear();assert(t62_school::dispatch());assert(profile==robot::competition::selected);
 assert(count("open")==unsigned(robot::competition::selected==robot::competition::Profile::match_preload?1:2));
 std::cout<<"PASS actual school route: stage7 scores+retreats; stage1 does not score; one-stack preserved; Stack2 locked; profile="<<unsigned(profile)<<"\n";
}
