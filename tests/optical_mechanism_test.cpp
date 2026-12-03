#include "mechanisms.hpp"
#include <cassert>
#include <cstdio>
using namespace robot::mechanisms;
struct HW:Hardware{Mode m=Mode::disabled;int command=0;Mode mode()override{return m;}bool healthy()override{return true;}bool prepare_lift()override{return true;}bool reset_lift_position()override{return true;}double lift_position()override{return 0;}bool write_lift(LiftOutput)override{return true;}bool write_toggle(int c)override{command=c;return true;}bool write_claw(bool)override{return true;}};
int main(){HW h;Mechanisms m(h);assert(m.initialize_once({true,true,true,true,true},0));h.m=Mode::driver;assert(m.begin(h.m,10));
 DriverInput in;in.automatic_toggle=127;assert(m.driver_tick(in,20)&&h.command==127);
 in.x=true;assert(m.driver_tick(in,30)&&h.command==-127);in.b=true;assert(m.driver_tick(in,40)&&h.command==0);
 assert(m.stop());h.m=Mode::autonomous;assert(m.begin(h.m,50));assert(!m.driver_tick(in,60));assert(h.command==0);
 assert(m.auton_toggle(395,60));assert(h.command==127);
 for(unsigned t=65;t<455;t+=5){assert(m.auton_tick(t));assert(h.command==127);}
 assert(m.auton_tick(455));assert(h.command==0);h.m=Mode::disabled;assert(!m.driver_tick(in,460));assert(h.command==0);
 std::puts("PASS exclusive driver auto/manual priority and unchanged 395ms autonomous Toggle without Optical dependency");}
