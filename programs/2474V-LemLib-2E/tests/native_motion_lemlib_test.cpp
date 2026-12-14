#include "native_motion_lemlib.hpp"
#include <cassert>
#include <iostream>
using namespace robot::navigation;
int main(){
    Command c;c.kind=Kind::pose;c.x=-12;c.y=12;c.heading=-45;c.timeout_ms=1500;c.max_speed=40;c.min_speed=20;c.early_exit=5;c.forwards=false;c.lead=.4F;c.horizontal_drift=8;c.direction=Direction::counterclockwise;c.intent=Intent::transit;
    auto p=point_params(c);assert(!p.forwards&&p.maxSpeed==40&&p.minSpeed==20&&p.earlyExitRange==5);
    auto q=pose_params(c);assert(!q.forwards&&q.maxSpeed==40&&q.minSpeed==20&&q.earlyExitRange==5&&q.lead==.4F&&q.horizontalDrift==8);
    auto t=turn_params(c);assert(t.direction==lemlib::AngularDirection::CCW_COUNTERCLOCKWISE&&t.maxSpeed==40&&t.minSpeed==20&&t.earlyExitRange==5);
    c.direction=Direction::clockwise;auto s=swing_params(c);assert(s.direction==lemlib::AngularDirection::CW_CLOCKWISE&&s.maxSpeed==40&&s.minSpeed==20&&s.earlyExitRange==5);
    lemlib::Chassis chassis;pros::MotorGroup left,right;LemLibBackend backend(chassis,left,right);Mailbox m;auto ticket=m.submit(c);assert(ticket&&m.worker_once(backend));assert(m.collect(ticket)->result==Result::stop_failed);assert(chassis.calls==0&&left.writes==0&&right.writes==0&&!m.quiescent());
    std::cout<<"PASS: native parameter mapping and hard inhibit (mock API)\n";
}
