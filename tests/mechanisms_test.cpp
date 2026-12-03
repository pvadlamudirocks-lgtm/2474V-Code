#include "mechanisms.hpp"
#include <cassert>
#include <iostream>
#include <limits>
using namespace robot::mechanisms;
struct Fake:Hardware{
 Mode m=Mode::disabled;bool health=true,fail_lift=false,fail_toggle=false,fail_claw=false;double pos=0;int zeros=0,reset=0,writes=0,claw_writes=0;LiftOutput lift{};int tog=0;bool open=false;
 Mode mode()override{return m;}bool healthy()override{return health;}bool prepare_lift()override{return true;}bool reset_lift_position()override{++reset;pos=0;return true;}double lift_position()override{return pos;}
 bool write_lift(LiftOutput o)override{++writes;lift=o;if(!o.value)++zeros;return !fail_lift;}bool write_toggle(int c)override{tog=c;return !fail_toggle;}bool write_claw(bool x)override{++claw_writes;open=x;return !fail_claw;}
};
int main(){
 Fake f;Mechanisms m(f); Qualification q{true,true,true,true,true};assert(!m.initialize_once({},0));assert(f.writes==0);assert(!m.begin(Mode::driver,0));assert(m.initialize_once(q,0));assert(f.reset==1&&!f.open);assert(!m.initialize_once(q,1));
 f.m=Mode::driver;assert(m.begin(f.m,10));assert(m.driver_tick({true,false,false,false,true,false},20));assert(f.lift.velocity&&f.lift.value==200&&f.tog==127);
 f.pos=20;assert(m.driver_tick({false,true,false,true,false,true},30));assert(f.lift.value==-config::down_rpm&&f.tog==-127&&f.open);
 assert(m.driver_tick({false,false,true,false,false,false},40));assert(f.lift.value==0&&!m.status().preset_accepted);assert(f.tog==0);
 assert(m.driver_tick({true,true,false,false,true,true},50));assert(f.lift.value==0&&f.tog==0);assert(m.stop());assert(f.reset==1&&f.open);
 f.m=Mode::autonomous;assert(m.begin(f.m,100));assert(!m.auton_target(401.7,1000,Finish::hold,100));assert(m.auton_target(401.7,1000,Finish::stop,100));assert(!m.auton_toggle(395,100));f.pos=401.7;
 for(unsigned t=110;t<=310;t+=10){assert(m.auton_tick(t));}
 assert(m.status().lift.result==LiftResult::reached&&f.lift.value==0);
 assert(m.auton_toggle(395,310));assert(!m.auton_claw(false));for(unsigned t=315;t<=705;t+=5){assert(m.auton_tick(t));}
 assert(f.tog==0&&m.status().toggle==ToggleResult::reached);assert(m.auton_claw(false));assert(!f.open);
 assert(m.auton_toggle(395,705));f.m=Mode::disabled;assert(!m.auton_tick(710));assert(f.tog==0&&f.lift.value==0&&m.status().toggle==ToggleResult::cancelled);assert(f.reset==1);
 f.m=Mode::autonomous;assert(m.begin(f.m,720));assert(m.auton_toggle(395,720));assert(!m.auton_tick(730));assert(f.tog==0);assert(m.begin(f.m,740));assert(m.auton_target(140.2,1000,Finish::stop,740));f.pos=std::numeric_limits<double>::quiet_NaN();assert(!m.auton_tick(750));assert(m.status().fault&&f.lift.value==0&&f.tog==0);assert(!m.begin(f.m,760));
 Fake g;Mechanisms n(g);assert(n.initialize_once(q,0));g.m=Mode::driver;assert(n.begin(g.m,0));g.fail_lift=true;int z=g.zeros;assert(!n.driver_tick({true,false,false,false,false,false},10));assert(g.zeros>z&&g.tog==0&&n.status().fault);assert(!n.begin(g.m,20));
 Fake h;Mechanisms k(h);assert(k.initialize_once(q,0));h.m=Mode::driver;assert(k.begin(h.m,0));h.fail_claw=true;assert(!k.driver_tick({false,false,false,true,false,false},10));assert(!k.status().claw_known&&k.status().fault);
 std::cout<<"mechanism session tests passed\n";
}
