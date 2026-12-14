#pragma once
#include "auton_commands.hpp"
#include "competition_session.hpp"
#include <string>
#include <vector>
#include <cmath>
namespace route_test {
struct Event {std::string kind;robot::auton::Pose pose{};double lift=0;};
inline std::vector<Event> events;
inline bool reject=false;
inline robot::competition::Profile profile{};
inline bool add(const char* kind,robot::auton::Pose p={},double lift=0){events.push_back({kind,p,lift});return !reject;}
}
namespace telemetry {template<class... A>int printf(const char*,A...){return 0;}}
namespace robot::auton {
class Routine {
public:
 bool fastPreload(Pose,Pose,Pose,Pose p,double,unsigned){return route_test::add("fast",p);}
 bool waitForLift(){return route_test::add("wait");}
 bool liftTo(double p,unsigned){return route_test::add("lift",{},p);}
 bool moveToPoint(float x,float y,unsigned,MoveToPointParams={}){return route_test::add("point",{x,y,0});}
 bool moveToPose(float x,float y,float h,unsigned,MoveToPoseParams={}){return route_test::add("pose",{x,y,h});}
 bool turnToHeading(float h,unsigned,TurnToHeadingParams={}){return route_test::add("turn",{0,0,h});}
 bool verifyTransit(Pose p,bool=false){return route_test::add("transit",p);}
 bool verifyPose(Pose p){return route_test::add("verify",p);}
 bool verifyRetreatTransit(Pose p){return route_test::add("retreat",p);}
 bool prepareStackPickup(Pose,Pose p){return route_test::add("pickup",p);}
 bool closeClaw(){return route_test::add("close");}
 bool openClaw(Pose p,double lift){return route_test::add("open",p,lift);}
 bool delay(unsigned){return route_test::add("delay");}
 bool finalApproach(Pose p,unsigned){return route_test::add("final",p);}
};
inline void runCompetitionSession(competition::Profile p,Pose,void(*body)(Routine&)){
 route_test::profile=p;Routine r;body(r);
}
}
