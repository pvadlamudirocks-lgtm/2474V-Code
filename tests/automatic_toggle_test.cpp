#include "optical_toggle.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>
using namespace robot::toggle_auto;
int main(){
 Classification c{true,350,20,200,250,.5,100};
 assert(classify(c,359,.8,200)==Color::red);assert(classify(c,0,.8,200)==Color::red);
 assert(classify(c,220,.8,200)==Color::blue);assert(classify(c,NAN,.8,200)==Color::unknown);
 assert(classify(c,220,.1,200)==Color::unknown);assert(classify(c,220,.8,1)==Color::unknown);
 auto ambiguous=c;ambiguous.blue_low=0;ambiguous.blue_high=20;assert(classify(ambiguous,10,.8,200)==Color::unknown);
 Controller idle;Config initial{true,1,50,100,500,100,50};
 for(unsigned t=0;t<1000;t+=50)assert(idle.update(initial,Color::red,{Color::unknown,false,t},t,true,false,false)==0);
 idle.cancel();for(unsigned t=0;t<1000;t+=50)assert(idle.update(initial,Color::red,{Color::red,true,t},t,true,false,false)==0);
 Controller stale;stale.update(initial,Color::red,{Color::blue,true,0},0,true,false,false);
 assert(stale.update(initial,Color::red,{Color::blue,true,100},100,true,false,false)==127);
 assert(stale.update(initial,Color::red,{Color::blue,true,0},150,true,false,false)==127);
 assert(stale.update(initial,Color::red,{Color::blue,true,0},250,true,false,false)==0);
 assert(stale.state()==State::sensor_fault);
 Config q{true,1,50,100,500,100,50};
 for(auto target:{Color::red,Color::blue}){
  Controller a;auto wrong=target==Color::red?Color::blue:Color::red;
  auto tick=[&](unsigned t,Color color,bool driver=true,bool auton=false,bool manual=false){return a.update(q,target,{color,color!=Color::unknown,t},t,driver,auton,manual);};
  assert(tick(0,wrong)==0);assert(tick(100,wrong)==127);
  assert(tick(150,target)==127);assert(tick(200,target)==0);
  assert(tick(250,wrong)==0);assert(tick(350,wrong)==127);
  assert(tick(400,wrong,true,false,true)==0);assert(tick(500,wrong)==0);
  assert(tick(550,target)==0);assert(tick(600,target)==0);assert(tick(650,wrong)==0);assert(tick(750,wrong)==127);
  assert(tick(800,wrong,true,true)==0);assert(a.state()==State::idle);
  for(auto color:{Color::red,Color::blue,Color::unknown})for(unsigned t=0;t<1000;t+=50)assert(tick(t,color,true,true)==0);
  a.cancel();assert(tick(0,wrong)==0);assert(tick(100,wrong)==127);assert(tick(150,Color::unknown)==127);assert(tick(250,Color::unknown)==0);
  a.cancel();tick(0,wrong);tick(100,wrong);assert(tick(600,wrong)==0);assert(a.state()==State::timeout);
  assert(tick(700,wrong,false)==0);
 }
 assert(!config.qualified);std::puts("PASS automatic Toggle classification, manual priority, rearm, faults, deadlines and autonomous veto for Red/Blue");
 static_assert(int(target)==VALKYRIE_ALLIANCE);static_assert(portMapValid());
}
