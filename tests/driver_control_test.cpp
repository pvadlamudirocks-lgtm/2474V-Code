#include "driver_control.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <vector>
using namespace robot::driver;
namespace {
unsigned checks = 0;
void require(bool cond, const char* message) {
    ++checks;
    if (!cond) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
bool same(Pair a, Pair b) { return a.left == b.left && a.right == b.right; }
bool near(double a, double b) { return std::abs(a-b) < 1e-9; }
// Independent oracle follows the original TWO sign inversions and clamp function.
int legacy_dz(int input) { if (input >= -5 && input <= 5) return 0; return input; }
int legacy_clamp(double output) { if (output > 127.0) return 127; if (output < -127.0) return -127; return static_cast<int>(output); }
Pair legacy_mixer(int forward_input, int turn_input) {
    const int forward = legacy_dz(forward_input);
    const int turn = legacy_dz(turn_input);
    const int amplified_turn = legacy_clamp(-turn * 1.30);
    return {legacy_clamp(forward + amplified_turn), legacy_clamp(forward - amplified_turn)};
}
Feedback f(double l=0, double r=0, std::uint32_t epoch=7, std::uint32_t ms=2000) {
    return {{l,Units::counts,true},{r,Units::counts,true},epoch,ms,true};
}
constexpr Mode driver_mode{false,false,2000};
Ticket grant(Ownership& o) { auto t=o.request_quiescence(); require(t!=0,"quiescence ticket"); require(o.acknowledge_quiescence(t),"quiescence ack"); require(o.grant_driver(t,driver_mode),"grant"); return t; }
struct Fake final : Hardware {
    Mode m=driver_mode;
    std::optional<Input> in=Input{};
    Feedback sample=f();
    std::vector<Pair> writes;
    std::vector<Brake> modes;
    bool disable_on_read=false, fail_write=false, fail_brake=false;
    Mode mode() override { return m; }
    std::optional<Input> read_input() override { return in; }
    Feedback read_feedback() override { if(disable_on_read) m.disabled=true; return sample; }
    bool set_brake(Brake b) override { modes.push_back(b); return !fail_brake; }
    bool write_mv(Pair p) override { writes.push_back(p); return !fail_write; }
};
void mixer_tests() {
    unsigned pairs=0;
    for(int y=-127;y<=127;++y) for(int x=-127;x<=127;++x) {
        auto a=arcade_mix(y,x); require(a && same(*a,legacy_mixer(y,-x)),"exhaustive legacy mixer"); ++pairs;
    }
    std::cout << "PASS: " << pairs << " joystick pairs\n";
    for(int i=-127;i<=127;++i) require(command_to_mv(i)==static_cast<int>(i*(12000.0/127.0)),"voltage conversion");
    require(!arcade_mix(128,0)&&!arcade_mix(0,-128),"input outside range");
    require(same(*arcade_mix(6,6),{13,-1}),"residual output preserved");
    require(same(*arcade_mix(127,127),{127,0}),"pre-mix turn saturation");
    require(command_to_mv(999)==12000 && command_to_mv(-999)==-12000,"voltage boundary");
    require(command_to_mv(63)==5952 && command_to_mv(-63)==-5952,"truncation");
}
void encoder_tests() {
    const double wheel_dist=2.75*std::acos(-1.0)*0.75;
    for (double direction : {-1.0,1.0}) {
        require(near(*legacy_inches({direction*300,Units::counts,true}),direction*wheel_dist),"counts scale");
        require(near(*legacy_inches({direction,Units::rotations,true}),direction*wheel_dist),"rotation scale");
        require(near(*legacy_inches({direction*360,Units::degrees,true}),direction*wheel_dist),"degrees scale");
    }
    require(near(*legacy_inches({-1.9,Units::counts,true}),-wheel_dist/300),"count truncation toward zero");
    require(!legacy_inches({1,Units::unknown,true}),"unknown units");
    require(!legacy_inches({1,Units::counts,false}),"wrong cartridge");
    require(!legacy_inches({std::numeric_limits<double>::quiet_NaN(),Units::counts,true}),"NaN");
    require(!legacy_inches({std::numeric_limits<double>::infinity(),Units::rotations,true}),"infinity");
    require(!legacy_inches({2147483647.0,Units::counts,true}),"integer error sentinel");
    require(!legacy_inches({1e300,Units::rotations,true}),"overflow");
    require(!normalize(f(),2101),"stale acquisition sample");
    auto bad=f(); bad.valid=false; require(!normalize(bad,2000),"invalid batch");
    auto mixed=f(300,0); mixed.right={1,Units::rotations,true};
    auto p=normalize(mixed,2000); require(p && near(p->left,p->right),"asymmetric units same displacement");
}
void control_tests() {
    Control c; require(c.begin(f(1000,-200),2000,true),"entry nonzero");
    require(same(*c.step({},f(1000,-200),2000),{}),"no lurch at rebase");
    require(same(*c.step({13,10,false},f(1200,-100),2000),{26,0}),"one-side zero no hold");
    auto target=c.targets(); require(near(target.left,*legacy_inches(f(1200,-100).left)) && near(target.right,*legacy_inches(f(1200,-100).right)),"both targets refreshed");
    auto neutral=c.step({},f(1500,-400),2000); require(neutral && same(*neutral,{-19,19}),"both neutral brake on last moving sample");
    require(near(c.targets().left,target.left),"neutral does not refresh");
    require(same(*c.step({},f(100000,-100000),2000),{-127,127}),"hold saturated safely");
    require(same(*c.step({0,0,true},f(300,400),2000),{}),"UP neutral no hold");
    require(c.brake()==Brake::coast,"UP selects coast");
    require(same(*c.step({0,0,true},f(900,900),2000),{}),"UP repeat remains coast");
    require(c.brake()==Brake::coast,"one-way latch");
    require(same(*c.step({50,10,false},f(),2000),{63,37}),"coast moving commands");
    c.end(); require(c.begin(f(900,900),2000,true),"new session"); require(c.brake()==Brake::brake,"new entry restores brake");
    require(same(*c.step({},f(900,900),2000),{}),"new entry rebase");
    auto changed=f(900,900); changed.right.units=Units::rotations;
    require(!c.step({},changed,2000)&&c.fault()==Fault::epoch_changed,"unexpected unit change fault");
    require(!c.begin(f(),2000,true),"fault cannot auto reset");
    Control epoch; require(epoch.begin(f(),2000,true),"epoch begin");
    require(!epoch.step({},f(0,0,8),2000)&&epoch.fault()==Fault::epoch_changed,"external tare epoch fault");
    Control unqualified; require(!unqualified.begin(f(),2000,false),"physical scale gate");
    Control stale; require(stale.begin(f(),2000,true),"stale begin"); require(!stale.step({},f(),2101),"stale fault");
    Control quant; require(quant.begin(f(),2000,true),"quant begin");
    require(same(*quant.step({},f(10,-10),2000),{}),"no extra brake deadband; truncation");
    require(same(*quant.step({},f(20,-20),2000),{-1,1}),"small brake command");
}
void ownership_tests() {
    Ownership o; Fake hw; Session s(o,hw);
    auto t=o.request_quiescence(); require(!o.grant_driver(t,driver_mode),"unacknowledged native worker blocks driver");
    require(!s.begin(t,true)&&hw.writes.empty(),"no writes while waiting");
    auto next=o.request_quiescence(); require(!o.acknowledge_quiescence(t),"stale worker ack rejected");
    require(o.acknowledge_quiescence(next),"correct worker ack");
    require(!o.grant_driver(next,{true,false,2000}),"disabled rejects grant");
    require(!o.grant_driver(next,{false,true,2000}),"autonomous rejects grant");
    require(!o.grant_driver(next,{false,false,1499}),"startup inhibit");
    require(o.grant_driver(next,driver_mode),"qualified mode grant");
    require(o.request_quiescence()==0,"cannot revoke live driver before stop");
    require(s.begin(next,true),"driver begin");
    auto n=hw.writes.size(); require(!s.tick(t)&&hw.writes.size()==n,"stale driver tick never writes");
    hw.in=Input{50,10,false}; require(s.tick(next)&&same(hw.writes.back(),{5952,3496}),"authorized drive output");
    hw.in=Input{0,0,true}; require(s.tick(next)&&hw.modes.back()==Brake::coast,"adapter coast");
    require(s.stop(next)&&same(hw.writes.back(),{})&&hw.modes.back()==Brake::brake,"explicit stop and restore");
    n=hw.writes.size(); require(!s.tick(next)&&hw.writes.size()==n,"old lease no writes after release");
    auto newer=grant(o); require(s.begin(newer,true),"clean new lease");
    hw.in=Input{100,0,false}; hw.disable_on_read=true;
    n=hw.writes.size(); require(!s.tick(newer),"mode flip while calculating");
    for(std::size_t i=n;i<hw.writes.size();++i)require(same(hw.writes[i],{}),"no nonzero after disable");
    require(o.request_quiescence()==0,"faulted owner cannot grant again");
    Ownership o2; Fake hw2; Session s2(o2,hw2); auto l=grant(o2); require(s2.begin(l,true),"write-failure entry");
    hw2.in=Input{100,0,false}; hw2.fail_write=true;
    require(!s2.tick(l)&&s2.fault()==Fault::hardware,"write error latched");
    require(same(hw2.writes.back(),{}),"zero retry after write error");
    require(o2.request_quiescence()==0,"write failure blocks lease");
    Ownership o3; Fake hw3; Session s3(o3,hw3); auto l3=grant(o3); require(!s3.begin(l3,false),"session scale not qualified");
    require(o3.request_quiescence()==0,"unqualified session remains faulted");
    Ownership o4; Fake hw4; Session s4(o4,hw4); auto l4=grant(o4); require(s4.begin(l4,true),"stop failure entry");
    hw4.fail_write=true; require(!s4.stop(l4)&&o4.request_quiescence()==0,"failed zero prevents new lease");
}
} // namespace
int main(){mixer_tests();encoder_tests();control_tests();ownership_tests();std::cout<<"PASS: "<<checks<<" total assertions (includes 65,025 joystick cases)\n";}
