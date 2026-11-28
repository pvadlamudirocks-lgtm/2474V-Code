#include "robot_lifecycle.hpp"
#include <cassert>
#include <iostream>
namespace d=robot::driver;namespace m=robot::mechanisms;namespace l=robot::lifecycle;
struct Drive: d::Hardware{
    d::Mode state{true,false,2000};d::Pair last{};d::Input input{};unsigned writes=0;bool fail_nonzero=false,fail_zero=false,fail_feedback=false;d::Brake brake=d::Brake::brake;
    d::Mode mode()override{return state;}
    std::optional<d::Input> read_input()override{return input;}
    d::Feedback read_feedback()override{return {{0,d::Units::counts,true},{0,d::Units::rotations,true},1,state.uptime_ms,!fail_feedback};}
    bool set_brake(d::Brake b)override{brake=b;return true;}
    bool write_mv(d::Pair p)override{last=p;++writes;return p.left||p.right?!fail_nonzero:!fail_zero;}
};
struct Mech:m::Hardware{
    Drive& d;explicit Mech(Drive& drive):d(drive){};
    m::LiftOutput lift{};int toggle=0;bool open=false,health=true,fail_nonzero=false;unsigned resets=0,writes=0;double pos=0;bool mismatch=false;
    m::Mode mode()override{return mismatch?m::Mode::autonomous:d.state.disabled?m::Mode::disabled:d.state.autonomous?m::Mode::autonomous:m::Mode::driver;}
    bool healthy()override{return health;}bool prepare_lift()override{return true;}
    bool reset_lift_position()override{++resets;pos=0;return true;}
    double lift_position()override{return pos;}
    bool write_lift(m::LiftOutput o)override{lift=o;++writes;return !o.value||!fail_nonzero;}
    bool write_toggle(int c)override{toggle=c;++writes;return true;}
    bool write_claw(bool b)override{open=b;return true;}
};
struct Buttons:l::Buttons{std::optional<m::DriverInput> in=m::DriverInput{};std::optional<m::DriverInput> read()override{return in;}};
struct Fixture{
    Drive d;Mech m{d};Buttons b;l::DriverOnlyRuntime rt{d,m,b};
    static constexpr l::Qualification q{true,true,true,{true,true,true,true,true}};
    void start(){assert(rt.initialize(q));d.state={false,false,3500};assert(rt.tick());assert(rt.status().state==l::State::driver);}
    bool step(unsigned ms=10){d.state.uptime_ms+=ms;return rt.tick();}
    void zero(){assert(d.last.left==0&&d.last.right==0&&m.lift.value==0&&m.toggle==0);}
};
int main(){
    {Fixture f;assert(!f.rt.tick());assert(!f.rt.initialize({}));assert(f.d.writes==0&&f.m.writes==0);f.d.state.disabled=false;assert(!f.rt.initialize(Fixture::q));assert(f.m.resets==0);f.d.state.disabled=true;f.start();assert(f.m.resets==1);assert(!f.rt.initialize(Fixture::q));}
    {Fixture f;assert(f.rt.initialize(Fixture::q));f.d.state={false,false,3499};assert(f.rt.tick());assert(f.rt.status().state==l::State::idle);f.zero();f.d.state.uptime_ms=3500;assert(f.rt.tick());f.zero();}
    {Fixture f;f.start();f.d.input={50,10,false};f.b.in=m::DriverInput{true,false,false,true,true,false};assert(f.step());assert(f.d.last.left==d::command_to_mv(63)&&f.d.last.right==d::command_to_mv(37));assert(f.m.lift.value==200&&f.m.lift.velocity&&f.m.toggle==127&&f.m.open);f.d.state.disabled=true;assert(f.step());f.zero();assert(f.m.open&&f.m.resets==1);unsigned w=f.d.writes;assert(f.step());assert(f.d.writes==w);f.d.state={false,true,3600};assert(f.step());assert(f.d.writes==w);f.d.state.autonomous=false;assert(f.step());f.zero();assert(f.m.resets==1);f.d.input={};f.b.in=m::DriverInput{};assert(f.step());f.zero();assert(f.rt.halt());assert(!f.step());}
    {Fixture f;f.start();f.d.input={50,0,true};assert(f.step());assert(f.d.brake==d::Brake::coast);f.d.state.autonomous=true;assert(f.step());f.zero();assert(f.d.brake==d::Brake::brake);f.d.state.autonomous=false;assert(f.step());assert(f.m.resets==1&&f.d.brake==d::Brake::brake);}
    {Fixture f;f.start();f.d.input={60,0,false};assert(f.step());f.b.in=std::nullopt;assert(!f.step());f.zero();assert(f.rt.status().state==l::State::fault);assert(!f.step());}
    {Fixture f;f.start();f.d.input={60,0,false};f.b.in=m::DriverInput{true,false,false,false,true,false};assert(f.step());assert(!f.step(101));f.zero();assert(f.rt.status().reason==l::Reason::update_gap);}
    {Fixture f;f.start();f.m.mismatch=true;assert(!f.step());f.zero();assert(f.rt.status().reason==l::Reason::mode_mismatch);}
    {Fixture f;f.start();f.d.fail_nonzero=true;f.d.input={70,0,false};assert(!f.step());f.zero();assert(f.rt.status().state==l::State::fault);}
    {Fixture f;f.start();f.d.input={60,0,false};f.m.fail_nonzero=true;f.b.in=m::DriverInput{true,false,false,false,false,false};assert(!f.step());f.zero();assert(f.rt.status().state==l::State::fault);}
    {Fixture f;f.start();f.d.fail_zero=true;f.d.state.disabled=true;assert(!f.step());assert(f.rt.status().reason==l::Reason::stop_failure);assert(f.m.lift.value==0&&f.m.toggle==0);}
    {Fixture f;f.d.fail_feedback=true;assert(!f.rt.initialize(Fixture::q));assert(f.m.resets==0);assert(f.rt.status().state==l::State::fault);}
    {Fixture f;f.m.health=false;assert(!f.rt.initialize(Fixture::q));f.zero();assert(f.m.resets==0);assert(!f.rt.initialize(Fixture::q));}
    std::cout<<"PASS: 12 lifecycle scenarios\n";
}
