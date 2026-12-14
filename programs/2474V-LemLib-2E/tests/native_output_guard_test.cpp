#include "native_output_guard.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>
using namespace robot::navigation;
struct Event{Side side;int cmd;bool zero;};
struct Fake:OutputEnvironment{
    std::atomic<bool>* cancel=nullptr;bool owner=true,enabled=true,health=true;
    bool fail_left=false,fail_right=false,fail_zero_left=false,fail_zero_right=false;
    bool cancel_after_left=false,disable_after_left=false,delay_health=false;
    std::uint32_t now=10;std::vector<Event> events;
    bool owns_output()override{return owner;}
    std::uint32_t now_ms()override{return now;}
    bool autonomous_enabled()override{return enabled;}
    bool healthy()override{if(delay_health)now+=1000;return health;}
    bool move(Side s,int c)override{
        events.push_back({s,c,false});
        if(s==Side::left){if(cancel_after_left&&cancel)cancel->store(true);if(disable_after_left)enabled=false;return !fail_left;}
        return !fail_right;
    }
    bool zero(Side s)override{events.push_back({s,0,true});return s==Side::left?!fail_zero_left:!fail_zero_right;}
};
Command cmd(Kind kind=Kind::pose,int cap=40){Command c{};c.kind=kind;c.timeout_ms=500;c.max_speed=cap;return c;}
int main(){
    int cases=0;
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(!g.pair(10,10));assert(f.events.empty());++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));assert(g.pair(60,-30));assert(f.events[0].cmd==40&&f.events[1].cmd==-20);assert(g.finish());assert(g.stop_confirmed());assert(f.events.size()==4);assert(g.finish());assert(f.events.size()==4);++cases;}
    for(int cap=1;cap<=127;++cap){Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(Kind::point,cap),c,f,10);assert(g.enter(Kind::point,cap,500,false));for(int l=-250;l<=250;l+=25)for(int r=-250;r<=250;r+=25){assert(g.pair(l,r));assert(std::abs(f.events[f.events.size()-2].cmd)<=cap);assert(std::abs(f.events.back().cmd)<=cap);}assert(g.finish());++cases;}
    for(double bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}){Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));assert(!g.pair(bad,20));assert(g.fault()==OutputFault::numeric);for(auto e:f.events)assert(e.zero);assert(!g.finish());++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));assert(g.pair(std::numeric_limits<double>::max(),-std::numeric_limits<double>::max()));assert(f.events[0].cmd==40&&f.events[1].cmd==-40);assert(g.finish());++cases;}
    for(int scenario=0;scenario<7;++scenario){Fake f;std::atomic<bool> c{false};f.cancel=&c;NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));switch(scenario){case 0:c=true;break;case 1:f.enabled=false;break;case 2:f.health=false;break;case 3:f.now=510;break;case 4:f.delay_health=true;break;case 5:f.cancel_after_left=true;break;case 6:f.disable_after_left=true;break;}assert(!g.pair(30,30));int powered=0;for(auto e:f.events)if(!e.zero)++powered;assert(powered==(scenario>=5?1:0));assert(!g.finish());assert(g.stop_confirmed());++cases;}
    for(int scenario=0;scenario<2;++scenario){Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));f.fail_left=scenario==0;f.fail_right=scenario==1;assert(!g.pair(30,30));assert(g.fault()==OutputFault::write);assert(f.events[f.events.size()-2].zero&&f.events.back().zero);assert(!g.finish());++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));f.fail_zero_left=true;assert(!g.finish());assert(!g.stop_confirmed());assert(f.events.size()==2);assert(g.fault()==OutputFault::stop);++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));f.owner=false;assert(!g.pair(20,20));assert(!g.finish());assert(f.events.empty());++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(!g.enter(Kind::pose,60,500,false));assert(!g.finish());for(auto e:f.events)assert(e.zero);++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(!g.enter(Kind::pose,40,500,true));assert(!g.finish());++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(Kind::swing),c,f,10);assert(!g.enter(Kind::swing,40,500,false));assert(g.fault()==OutputFault::unsupported);assert(!g.finish());++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10),h(cmd(),c,f,10);assert(bind_native_output(g));assert(active_native_output()==&g);assert(!bind_native_output(h));assert(!unbind_native_output(h));f.owner=false;assert(!active_native_output());f.owner=true;assert(unbind_native_output(g));assert(!active_native_output());++cases;}
    {Fake f;std::atomic<bool> c{false};f.now=5;NativeOutputGuard g(cmd(),c,f,UINT32_MAX-10);assert(g.enter(Kind::pose,40,500,false));assert(g.finish());++cases;}
    {Fake f;std::atomic<bool> c{false};NativeOutputGuard g(cmd(),c,f,10);assert(g.enter(Kind::pose,40,500,false));assert(!g.numbers({0.0,NAN}));assert(!g.finish());++cases;}
    std::cout<<"native output guard: "<<cases<<" scenarios/cap sweeps passed ("<<127*21*21<<" bounded output pairs)\n";
}
