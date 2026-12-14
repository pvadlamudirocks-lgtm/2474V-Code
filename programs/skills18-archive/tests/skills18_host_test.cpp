#include "v8_lift_service.hpp"
#include "competition_session.hpp"
#include <cassert>
#include <iostream>
using namespace robot;
int main(){
 using namespace competition;
 auto p=Profile::skills_neutral;
 assert(duration(p)==60000);
 for(unsigned s=0;s<16;s++) assert(authorized(p,decodeStatus(s))==((s&3)==2));
 assert((Window{0,60000}.outputAllowed(59649))); // corrected below for assert macro
 assert((!Window{0,60000}.outputAllowed(59650)));
 auto stage=skills18::staging(); assert(std::abs(std::hypot(stage.x-skills18::goal.x,stage.y-skills18::goal.y)-8)<.001);
 assert(skills18::goalEnvelope(skills18::goal)); assert(!skills18::goalEnvelope({2.556f,54.381f,-4.27f}));
 auton::V8LiftService lift(false,true,true,true,true); int mv=0; unsigned t=100;
 assert(lift.begin(-.7,t));
 assert(!lift.target(-25,4000,0,t));
 assert(lift.target(skills18::clearance,4000,0,t));
 for(int i=0;i<30;i++){t+=10;assert(lift.update(skills18::clearance,t,mv));}
 assert(lift.status().settled);
 assert(lift.target(skills18::score,4000,skills18::clearance,t));
 for(double pos=320;pos>skills18::score;pos-=5){t+=10;assert(lift.update(pos,t,mv));if(pos<skills18::score+35)assert(mv>=-1200);}
 for(int i=0;i<30;i++){t+=10;assert(lift.update(skills18::score,t,mv));assert(mv>=0);}
 assert(lift.status().settled);assert(lift.settleAccepted(skills18::score,skills18::score));
 t+=10;assert(lift.update(-26,t,mv)&&mv>=0);t+=10;assert(!lift.update(-29,t,mv));
 auton::V8LiftService normal(false,true,true,true);assert(normal.begin(0,0));assert(!normal.target(skills18::score,4000,0,0));
 std::cout<<"SKILLS18 host bounds, lift, pose, profile tests PASS\n";
}
