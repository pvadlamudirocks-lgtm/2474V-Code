#pragma once
#include "pinnacle_offline.hpp"
namespace robot::pinnacle::author {
// All pose inputs use inches, clockwise degrees from +Y. These builders do not
// certify geometry or enable hardware. Path/region arrays must have static lifetime.
constexpr Stage straight(Pose from,Pose to,unsigned ms,double speed,double corridor,double clearance,bool reverse=false){
 Stage s;s.action=Action::move;s.from=from;s.target=to;s.timeout=ms;s.speed=speed;s.corridor=corridor;s.clearance=clearance;s.reverse=reverse;return s;
}
constexpr Stage transitRaise(Pose from,Pose to,unsigned ms,double speed,double corridor,double entry_lift,double target_lift,double clearance,double trigger,bool reverse=false){
 auto s=straight(from,to,ms,speed,corridor,clearance,reverse);s.action=Action::transit_raise;
 s.entry_lift=entry_lift;s.lift=target_lift;s.trigger=trigger;return s;
}
constexpr Stage turn(Pose at,unsigned ms,double speed,double clearance,Region goal={},Region loader={}){
 Stage s;s.action=Action::turn;s.target=at;s.timeout=ms;s.speed=speed;s.clearance=clearance;s.goal_clear_region=goal;s.loader_clear_region=loader;return s;
}
constexpr Stage boomerang(Pose from,Pose to,unsigned ms,Navigation navigation,Region goal={},Region loader={}){
 Stage s;s.action=Action::navigate;s.from=from;s.target=to;s.timeout=ms;s.navigation=navigation;s.goal_clear_region=goal;s.loader_clear_region=loader;return s;
}
constexpr Stage lift(double angle,unsigned ms,Region goal={},Region loader={}){
 Stage s;s.action=Action::lift;s.lift=angle;s.timeout=ms;s.goal_clear_region=goal;s.loader_clear_region=loader;return s;
}
// Uses the same Action::lift executor and its existing <=400-degree envelope.
// Invalid/unmeasured heights become an invalid target rejected by preflight.
inline Stage liftHeight(double inches,geometry::HeightReference ref,unsigned ms,Region goal={},Region loader={}){
 const auto d=geometry::liftDegrees(inches,ref);
 return lift(d&&*d<=geometry::height_command_ceiling_deg?*d:unknown,ms,goal,loader);
}
constexpr Stage claw(Action action,Pose at,double angle,unsigned dwell,unsigned ms){
 Stage s;s.action=action;s.target=at;s.lift=angle;s.claw_dwell_ms=dwell;s.timeout=ms;return s;
}
constexpr Stage close(Pose at,double angle,unsigned dwell,unsigned ms){return claw(Action::close,at,angle,dwell,ms);}
constexpr Stage fieldCollectionClose(Pose at,double angle,unsigned dwell,unsigned ms){
 auto s=close(at,angle,dwell,ms);s.collection_source=CollectionSource::field_stack;return s;
}
constexpr Stage score(Pose at,double angle,unsigned dwell,unsigned ms){return claw(Action::score_open,at,angle,dwell,ms);}
constexpr Stage collectionOpen(Pose at,double angle,unsigned dwell,unsigned ms){return claw(Action::collection_open,at,angle,dwell,ms);}
constexpr Stage loaderHandoff(unsigned ms){Stage s;s.action=Action::loader_handoff;s.timeout=ms;return s;}
constexpr Stage wallCheckpoint(int sensor,Wall wall,unsigned ms,FrontProfile profile=FrontProfile::none){
 Stage s;s.action=Action::wall_checkpoint;s.sensor=sensor;s.wall=wall;s.timeout=ms;s.front_profile=profile;return s;
}
constexpr Stage dock(Pose from,Pose to,unsigned ms,double speed,double corridor,double clearance,bool reverse,int sensor,Dock d,FrontProfile profile=FrontProfile::none){
 auto s=straight(from,to,ms,speed,corridor,clearance,reverse);s.action=Action::dock;s.sensor=sensor;s.docking=d;s.front_profile=profile;return s;
}
// Route list is authored in src/autons.cpp. All measured plan settings stay in pinnacle_config.hpp.
}
