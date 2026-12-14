#include "native_mechanism_service.hpp"
#include <cassert>
#include <iostream>
namespace m=robot::mechanisms;namespace n=robot::navigation;
struct Hardware:m::Hardware{
    m::Mode state=m::Mode::disabled;double p=0;int writes=0;bool health=true; m::LiftOutput out{};
    m::Mode mode()override{return state;}bool healthy()override{return health;}bool prepare_lift()override{return true;}bool reset_lift_position()override{p=0;return true;}
    double lift_position()override{return p;}bool write_lift(m::LiftOutput v)override{++writes;out=v;return true;}bool write_toggle(int)override{return true;}bool write_claw(bool)override{return true;}
};
struct Backend:n::Backend{bool execute(const n::Command&,const std::atomic<bool>&)override{return true;}bool stop()override{return true;}};
int main(){Hardware h;m::Mechanisms mech(h);n::MechanismService service(mech,h);n::Mailbox box;n::Supervisor sup(box,service);Backend b;
    assert(mech.initialize_once({true,true,true,true,true},0));h.state=m::Mode::autonomous;assert(mech.begin(h.state,0));assert(mech.auton_target(401.7,1000,m::Finish::stop,0));
    n::Command c;c.kind=n::Kind::pose;c.x=-12;c.y=12;c.heading=-45;c.timeout_ms=1000;c.max_speed=70;
    assert(sup.start(c,0));sup.tick(10);assert(h.out.value==12000&&!sup.can_release_drive());h.p=401.7;
    for(unsigned t=20;t<=220;t+=10)sup.tick(t);
    assert(mech.status().lift.result==m::LiftResult::reached&&h.out.value==0);assert(box.worker_once(b));sup.tick(230);assert(sup.candidate_arrival({-12,12,315}));
    assert(mech.auton_target(140.2,1000,m::Finish::stop,230));assert(sup.start(c,230));sup.tick(240);assert(h.out.value<0);h.health=false;sup.tick(250);assert(sup.state()==n::State::draining&&h.out.value==0);assert(box.worker_once(b));sup.tick(260);assert(sup.state()==n::State::fault&&!sup.can_release_drive());
    std::cout<<"PASS: Phase 2C mechanism service with motion supervisor (simulated hardware)\n";
}
