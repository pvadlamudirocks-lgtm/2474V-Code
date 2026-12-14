#include "interlocked_hardware.hpp"
#include <cassert>
#include <thread>
#include <iostream>
namespace i=robot::integration;namespace d=robot::driver;namespace m=robot::mechanisms;
struct Wait:i::OutputWait{void pause()override{std::this_thread::yield();}};
struct Drive:d::Hardware{int calls=0,last=0;bool fail=false;d::Mode mode()override{return {};}std::optional<d::Input>read_input()override{return {};}d::Feedback read_feedback()override{return {};}bool set_brake(d::Brake)override{return true;}bool write_mv(d::Pair p)override{++calls;last=p.left;return !fail;}};
struct Mech:m::Hardware{int lift=0,toggle=0,claw=0;bool fail=false;m::Mode mode()override{return m::Mode::disabled;}bool healthy()override{return true;}bool prepare_lift()override{return true;}bool reset_lift_position()override{return true;}double lift_position()override{return 0;}bool write_lift(m::LiftOutput o)override{lift=o.value;return !fail;}bool write_toggle(int c)override{toggle=c;return true;}bool write_claw(bool)override{++claw;return true;}};
int main(){
    {i::OutputInterlock gate;Wait w;Drive raw;Mech rm;i::InterlockedDrive d(raw,gate,w);i::InterlockedMechanisms m(rm,gate,w);assert(!d.write_mv({1,1})&&!m.write_toggle(10)&&!m.write_claw(true)&&!m.reset_lift_position());assert(raw.calls==0&&rm.claw==0);assert(gate.arm(100));assert(d.write_mv({20,20})&&m.write_toggle(30)&&m.write_lift({false,50}));gate.monitor(199);assert(gate.permitted());gate.monitor(200);assert(gate.fault()==i::OutputInterlock::Fault::heartbeat);assert(!d.write_mv({20,20})&&!m.write_toggle(10)&&!m.write_claw(true));assert(i::emergency_zero(gate,raw,rm)&&raw.last==0&&rm.lift==0&&rm.toggle==0&&rm.claw==0);assert(!gate.arm(500));}
    {i::OutputInterlock g;assert(g.arm(0xfffffff0u));g.monitor(10);assert(g.permitted());g.monitor(84);assert(g.fault()==i::OutputInterlock::Fault::heartbeat);}
    {i::OutputInterlock g;assert(g.arm(100));g.heartbeat(120);g.monitor(119);assert(g.permitted());g.deadline(120,40);g.monitor(159);assert(g.permitted());g.monitor(160);assert(g.fault()==i::OutputInterlock::Fault::deadline);}
    {i::OutputInterlock g;assert(g.arm(100));g.deadline(100,20);g.clear_deadline();g.monitor(121);assert(g.permitted());}
    {i::OutputInterlock g;Drive d;Mech m;assert(g.arm(0));{i::OutputLock l(g);assert(l);std::thread wd([&]{g.monitor(100);assert(!i::emergency_zero(g,d,m));});wd.join();assert(g.fault()==i::OutputInterlock::Fault::heartbeat&&d.calls==0);}assert(i::emergency_zero(g,d,m)&&d.calls==1);}
    {i::OutputInterlock g;Drive d;Mech m;Wait w;i::InterlockedDrive drive(d,g,w);assert(g.arm(0));d.fail=true;assert(!drive.write_mv({50,50}));assert(g.fault()==i::OutputInterlock::Fault::write);assert(!i::emergency_zero(g,d,m));d.fail=false;m.fail=true;assert(!i::emergency_zero(g,d,m));m.fail=false;assert(i::emergency_zero(g,d,m));}
    std::cout<<"PASS: interlock authorization, heartbeat, wraparound, deadline, contention, zero retries\n";
}
