#include "v8_lift_service.hpp"
#include "practice_approach_recovery.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace robot::auton;
int main(){
 int mv=0;
 V8LiftService p(false,true);assert(p.begin(0,0));assert(p.target(366.77,4000,0,0));
 assert(p.update(0,10,mv)&&mv==9000);
 assert(p.update(365,20,mv)&&mv<9000);
 assert(p.target(0,4000,366.77,20));
 assert(p.update(300,30,mv)&&mv==-6000);
 assert(p.update(65,40,mv)&&mv>=-1500&&mv<0);
 assert(p.update(10,50,mv)&&mv>=-600&&mv<0);
 assert(p.update(2,60,mv)&&mv>=0);
 assert(p.update(-3.77,70,mv)&&mv>=600&&mv<=900&&p.recovering()&&!p.status().settled);
 assert(p.update(-1.5,80,mv)&&!p.recovering()&&!p.status().settled);
 for(unsigned t=90;t<=280;t+=10)assert(p.update(0,t,mv));
 assert(p.status().settled);
 assert(!p.target(-1,1000,0,280));assert(!p.target(401,1000,0,280));
 assert(!p.update(401,290,mv)&&mv==0);
 V8LiftService legacy;assert(legacy.begin(0,0));assert(legacy.target(366.77,4000,0,0));assert(legacy.update(0,10,mv)&&mv==6000);assert(!legacy.update(-3.77,20,mv)&&mv==0);
 V8LiftService stuck(false,true);assert(stuck.begin(0,0));assert(stuck.target(0,1000,10,0));
 for(unsigned t=10;t<360;t+=10)assert(stuck.update(-3.77,t,mv)&&!stuck.status().settled);
 assert(!stuck.update(-3.77,360,mv)&&mv==0);
 V8LiftService floor(false,true);assert(floor.begin(0,0));assert(!floor.update(-5.01,10,mv)&&mv==0);
 V8LiftService wrong(false,true);assert(wrong.begin(0,0));assert(wrong.target(366.77,1000,0,0));assert(!wrong.update(-3,10,mv)&&mv==0);
 V8LiftService invalid(false,true);assert(invalid.begin(0,0));assert(!invalid.update(NAN,10,mv)&&mv==0);
 V8LiftService gap(false,true);assert(gap.begin(0,0));assert(!gap.update(-3.77,101,mv)&&mv==0);
 V8LiftService timeout(false,true);assert(timeout.begin(0,0));assert(timeout.target(0,40,10,0));assert(!timeout.update(-3.77,40,mv)&&mv==0);
 assert(practiceApproachCorrection({0,0,0},{0,1,0}));
 assert(practiceApproachCorrection({0,0,90},{1,0,90}));
 assert(!practiceApproachCorrection({0,0,0},{0,-1,0}));
 assert(!practiceApproachCorrection({0,0,0},{1,1,0}));
 assert(!practiceApproachCorrection({14.402f,12.754f,78.77f},{14.715f,13.669f,77.70f}));
 assert(!practiceApproachCorrection({0,0,0},{0,2.01f,0}));
 assert(!practiceApproachCorrection({0,0,0},{0,.5f,0}));
 assert(!practiceApproachCorrection({0,0,0},{0,1,5}));
 std::cout<<"PASS practice home recovery, bounds, voltage, timeout, invalid feedback, legacy default, aligned correction\n";
}
