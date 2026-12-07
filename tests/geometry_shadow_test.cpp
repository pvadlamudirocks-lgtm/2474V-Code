#include "pinnacle_config.hpp"
#include "v8_lift_service.hpp"
#include <cassert>
#include <cstdio>
using namespace robot::pinnacle;
int main(){
 assert(std::abs(config::geometry[0].x+4.775)<1e-9&&config::geometry[0].y==2.25&&config::geometry[0].yaw==270);
 assert(!std::isfinite(config::geometry[2].x)&&!std::isfinite(config::geometry[2].y)); // P10 pending survey
 assert(!config::geometry[0].calibrated&&!config::geometry[2].calibrated&&!config::apply_distance_corrections);
 std::array<Range,3> r{{{254,63,20,0,100,true,true},{254,63,20,0,110,true,true},{254,63,20,0,120,true,true}}};
 Wall w;w.configured=w.unobstructed=true;w.x_axis=true;w.coordinate=-30;w.direction=-1;w.min_mm=20;w.max_mm=1000;w.min_incidence=.9;w.max_discrepancy=2;w.max_speed=0;w.stable_spread_mm=1;
 Pose original{-15,7,0};auto p=shadowCorrection(original,config::geometry[0],w,r,130,0,0,true,false);
 assert(p&&std::abs(p.pose.x+15.225)<.001&&p.pose.y==7&&original.x==-15&&!config::geometry[0].calibrated);
 assert(!wallCorrection(original,config::geometry[0],w,r,130,0,0,true,false));
 w.coordinate=30;w.direction=1;p=shadowCorrection({15.225,7,180},config::geometry[0],w,r,130,0,0,true,false);assert(p&&std::abs(p.pose.x-15.225)<.001);
 p=shadowCorrection({16,7,0},config::geometry[2],w,r,130,0,0,true,false);assert(!p);
 auto missing=r;missing[1].device=false;assert(!shadowCorrection(original,config::geometry[0],w,missing,130,0,0,true,false));
 assert(!shadowCorrection(original,config::geometry[0],w,r,900,0,0,true,false));
 assert(!shadowCorrection(original,config::geometry[0],w,r,130,10,0,true,false));
 assert(!shadowCorrection(original,config::geometry[1],w,r,130,0,0,true,false));
 robot::auton::V8LiftService lift;assert(lift.begin(0,0));assert(!lift.target(401.7,1000,0,10));assert(lift.target(400,1000,0,10));int mv=0;assert(!lift.update(401,20,mv)&&mv==0);
 Stage stages[3];stages[0].action=Action::close;stages[1].action=Action::lift;stages[1].lift=10;stages[2].action=Action::score_open;stages[2].lift=10;stages[2].target={0,0,0};
 for(auto& s:stages){s.timeout=1000;s.claw_dwell_ms=100;}
 Plan plan;plan.qualified=plan.frame_verified=plan.preload_only=true;plan.start={0,0,0};plan.stages=stages;plan.count=3;plan.xy_tolerance=.5;plan.heading_tolerance=1;plan.lift_tolerance=2;plan.preload={1,10,10};
 assert(!validate(plan)); // No stack, loader, retreat or distance qualification supplied.
 stages[1].action=Action::wall_checkpoint;assert(validate(plan));stages[1].action=Action::loader_handoff;assert(validate(plan));
 assert(!config::preload_review_approved&&!config::preload_competition_qualified&&!config::select_preload_fallback);
 std::puts("PASS measured geometry, shadow-only rejection/proposal, immutable odometry input, independent preload and 400-degree boundary");
}
