#include "lift_control.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace robot::mechanisms;
int main(){
 LiftControl l; assert(!l.ready()); assert(l.manual(true,false,0,0).value==0);assert(l.establish_home(0,0));assert(!l.establish_home(0,1));
 auto o=l.manual(true,false,0,10);assert(o.velocity&&o.value==200);o=l.manual(false,true,10,20);assert(o.velocity&&o.value==-config::down_rpm);
 assert(l.manual(false,true,2,30).value==0);assert(l.manual(true,false,3000,40).value==0);assert(l.manual(false,true,3000,50).value==-config::down_rpm);assert(l.manual(true,true,10,60).value==0);
 assert(!l.target(NAN,1000,Finish::stop,false,10,60));assert(!l.target(3001,1000,Finish::stop,false,10,60));assert(!l.target(38.5,0,Finish::stop,false,10,60));assert(!l.target(38.5,1000,Finish::hold,false,10,60));
 assert(l.target(401.7,1000,Finish::stop,false,0,70));assert(l.update(0,80).value==12000);assert(l.update(400,90).value==135); // truncation of floating error
 for(unsigned t=100;t<290;t+=10){assert(l.update(401, t).value>0);assert(!l.status().settled);}assert(l.update(401,290).value==0);assert(l.status().settled&&l.status().result==LiftResult::reached&&l.status().mode==LiftMode::idle);
 assert(l.target(140.2,1000,Finish::stop,false,401,300));assert(l.update(401,310).value==-12000);assert(l.update(140.2,420).value==0);assert(l.status().result==LiftResult::update_gap);
 assert(l.target(38.5,100,Finish::stop,false,100,500));assert(l.update(100,600).value==0);assert(l.status().result==LiftResult::timeout);
 assert(l.target(38.5,1000,Finish::hold,true,100,610));for(unsigned t=620;t<=820;t+=10)l.update(38.5,t);assert(l.status().mode==LiftMode::holding);assert(l.update(35,830).value==280);assert(!l.status().settled);
 assert(l.manual(true,false,35,840).value==200);assert(l.manual(false,false,35,850).value==0);assert(l.status().mode==LiftMode::idle);
 assert(l.target(38.5,1000,Finish::stop,false,35,860));assert(l.update(NAN,870).value==0);assert(l.status().mode==LiftMode::fault);assert(!l.ready());assert(!l.establish_home(0,880));
 // Finite out-of-range feedback is a directional limit, not a sensor fault.
 // Preserve the startup reference and permit an explicit inward manual recovery.
 LiftControl bad;assert(bad.establish_home(0,0));
 assert(bad.manual(true,false,90000,10).value==0);assert(bad.ready());assert(bad.status().result==LiftResult::limit);
 assert(!bad.target(38.5,1000,Finish::stop,false,90000,15));
 assert(bad.manual(false,true,90000,20).value==-config::down_rpm);assert(bad.ready());
 LiftControl low;assert(low.establish_home(0,0));
 assert(low.manual(false,true,-10,10).value==0);assert(low.ready());assert(low.status().result==LiftResult::limit);
 assert(!low.target(38.5,1000,Finish::stop,false,-10,15));
 assert(low.manual(true,false,-10,20).value==200);assert(low.ready());
 assert(!low.establish_home(0,30));
 LiftControl wrap;assert(wrap.establish_home(0,0xfffffff0u));assert(wrap.target(50,1000,Finish::stop,false,0,0xfffffff0u));assert(wrap.update(0,4).value==4000);
 std::cout<<"lift control tests passed\n";
}
