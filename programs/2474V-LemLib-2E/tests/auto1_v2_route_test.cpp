#include "simple_auton.hpp"
#include <cassert>
#include <cmath>
#include <vector>
#include <string>
#include <iostream>
namespace robot::auton {
static std::vector<std::string> events;
static std::vector<double> heights;
static unsigned fail_at=0;
static bool record(const char* name){events.emplace_back(name);return !fail_at||events.size()!=fail_at;}
struct Routine::State {};
void runPractice(const char* name,Pose start,unsigned deadline,void(*body)(Routine&)){
 assert(std::string(name)=="AUTO1"&&start.x==0&&start.y==0&&start.heading==0&&deadline==15000);
 Routine::State s;Routine r(s);body(r);
}
bool Routine::moveToPoint(float,float,unsigned,MoveToPointParams p){assert(p.maxSpeed==65&&p.minSpeed==0&&p.earlyExitRange==0);return record(p.forwards?"point":"retreat");}
bool Routine::turnToHeading(float,unsigned,TurnToHeadingParams p){assert(p.maxSpeed==65);return record("turn");}
bool Routine::moveToPose(float,float,float,unsigned,MoveToPoseParams p){assert(p.maxSpeed==65&&p.minSpeed==0&&p.earlyExitRange==0);return record("pose");}
bool Routine::liftTo(double d,unsigned){heights.push_back(d);return record("lift");}
bool Routine::waitForLift(){return record("liftwait");}
bool Routine::verifyPose(Pose){return record("verify");}
bool Routine::verifyApproach(Pose){return record("approachverify");}
bool Routine::finalApproach(Pose p,unsigned ms){assert(std::abs(p.x-15.692)<.001&&std::abs(p.y-13.882)<.001&&std::abs(p.heading-77.70)<.001&&ms==1400);return record("final");}
bool Routine::closeClaw(){return record("close");}
bool Routine::openClaw(Pose,double d){assert(d==0);return record("open");}
bool Routine::delay(unsigned ms){assert(ms==120);return record("clawdwell");}
}
int main(){using namespace robot::auton;
 assert(competition_autons::run());
 assert((heights==std::vector<double>{142.20,0,366.77,0,366.77,0}));
 const std::vector<std::string> expected={"point","verify","lift","liftwait","turn","point","verify","turn","final","lift","open","clawdwell","retreat","verify","pose","approachverify","close","clawdwell","lift","liftwait","turn","pose","approachverify","lift","open","clawdwell","retreat","verify","pose","approachverify","close","clawdwell","lift","liftwait","turn","pose","approachverify","lift","open","clawdwell","retreat","verify"};
 assert(events==expected);
 for(unsigned i=1;i<=expected.size();++i){events.clear();heights.clear();fail_at=i;assert(competition_autons::run());assert(events.size()==i);}
 std::cout<<"PASS full Auto1 route, heights, sequence, no separate nudge, short-circuit failure handling\n";
}
