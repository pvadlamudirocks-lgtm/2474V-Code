#include "competition_session.hpp"
#include "pros/misc.hpp"
#include <cassert>
#include <iostream>
using namespace robot::competition;
int main(){
 unsigned checks=0;
 for(unsigned bits=0;bits<32;++bits){
  Mode m{bool(bits&1),bool(bits&2),bool(bits&4),bool(bits&8),bool(bits&16)};
  for(Profile p:{Profile::match_preload,Profile::development_one_stack}){
   const bool expected=m.autonomous&&!m.disabled&&
     (p==Profile::match_preload||!m.field);
   assert(authorized(p,m)==expected);++checks;
  }
 }
 for(unsigned limit:{15000u,60000u})for(unsigned start:{0u,1000u,0xfffff000u}){
  Window w{start,limit};assert(w.outputAllowed(start));assert(w.outputAllowed(start+limit-351));
  assert(!w.outputAllowed(start+limit-350));assert(!w.outputAllowed(start+limit));checks+=4;
 }
 PeriodLatch gate;assert(gate.enter(true,0));assert(!gate.enter(true,0));
 gate.observe(false,1);assert(!gate.enter(false,1));assert(gate.enter(true,1));assert(!gate.enter(true,1));
 // A disabled callback boundary retained while the supervisor was busy.
 assert(gate.enter(true,2));assert(!gate.enter(true,2));checks+=7;
 sim::mode={true,true,false,false,true};observeMode(sim::mode,0);
 sim::mode={true,true,false,true,false};observeMode(sim::mode,100);
 observeMode(sim::mode,900);assert(begin(Profile::match_preload,900));assert(started()==100);
 assert(!begin(Profile::development_one_stack,901));assert(active()&&allowed(901));checks+=2;
 assert(allowed(14749));assert(!allowed(14750));assert(!allowed(15100));end();checks+=5;
 for(unsigned raw:{2u,6u,14u}){
  sim::mode=decodeStatus(1);observeMode(sim::mode,19000);
  sim::mode=decodeStatus(raw);observeMode(sim::mode,20000);
  assert(begin(Profile::match_preload,20000));assert(allowed(20000));end();checks+=2;
 }
 for(unsigned raw:{0u,1u,3u,5u,7u,15u}){
  sim::mode=decodeStatus(raw);observeMode(sim::mode,21000);
  assert(!begin(Profile::match_preload,21000));end();++checks;
 }
 assert(!decodeStatus(2).physical_switch&&!decodeStatus(2).connected&&decodeStatus(2).autonomous);
 assert(decodeStatus(6).physical_switch&&!decodeStatus(6).field);
 assert(decodeStatus(14).field&&!decodeStatus(14).physical_switch);checks+=3;
 sim::mode={true,false,true,false,true};observeMode(sim::mode,21000);
 sim::mode={true,false,true,true,false};observeMode(sim::mode,22000);
 assert(!begin(Profile::development_one_stack,22000));end();assert(begin(Profile::match_preload,22000));
 sim::mode.disabled=true;assert(!allowed(22001));end();checks+=3;
 sim::mode={true,true,false,false,true};observeMode(sim::mode,30000);
 sim::mode={true,true,false,true,false};observeMode(sim::mode,31000);
 assert(begin(Profile::development_one_stack,31000));assert(limit()==60000);
 assert(allowed(90649));assert(!allowed(90650));end();checks+=4;
 assert(routeStage(Profile::match_preload)==7&&routeStage(Profile::development_one_stack)==3);++checks;
 std::cout<<"PASS session authorization/deadlines/periods "<<checks<<" checks\n";
}
