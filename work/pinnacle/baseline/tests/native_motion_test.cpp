#include "native_motion.hpp"
#include <cassert>
#include <iostream>
#include <thread>
#include <limits>
#include <cmath>
using namespace robot::navigation;
struct B:Backend{
    std::atomic<bool> entered{false},release{true};bool stop_ok=true,run_ok=true;int runs=0,stops=0;
    bool execute(const Command&,const std::atomic<bool>&)override{++runs;entered.store(true);while(!release.load())std::this_thread::yield();return run_ok;}
    bool stop()override{++stops;return stop_ok;}
};
struct S:Service{bool enabled=true,healthy=true,stop_ok=true;int ticks=0,stops=0;bool auton_enabled()override{return enabled;}bool service_mechanisms(std::uint32_t)override{++ticks;return healthy;}bool stop_mechanisms()override{++stops;return stop_ok;}};
Command cmd(){Command c;c.kind=Kind::pose;c.x=-12;c.y=12;c.heading=-45;c.timeout_ms=1000;c.max_speed=70;return c;}
int main(){
    {auto c=cmd();assert(valid(c));assert(within(c,{-12,12,315}));assert(!within(c,{-11,12,315}));assert(!within(c,{-12,12,319}));assert(!within(c,{NAN,12,315}));c.max_speed=128;assert(!valid(c));c=cmd();c.timeout_ms=0;assert(!valid(c));c=cmd();c.lead=1.1F;assert(!valid(c));c=cmd();c.x=std::numeric_limits<float>::infinity();assert(!valid(c));c=cmd();c.min_speed=20;assert(!valid(c));c.intent=Intent::transit;c.early_exit=4;assert(valid(c));assert(!within(c,{-12,12,315}));}
    {Mailbox m;B b;auto t=m.submit(cmd());assert(t&& !m.quiescent());assert(!m.submit(cmd()));assert(!m.collect(t));assert(!m.cancel(t+1));assert(m.worker_once(b));assert(!m.quiescent());assert(!m.collect(t+1));auto r=m.collect(t);assert(r&&r->result==Result::returned&&m.quiescent());assert(!m.collect(t));auto u=m.submit(cmd());assert(u!=t&&!m.cancel(t));assert(m.cancel(u));assert(m.worker_once(b));assert(m.collect(u)->result==Result::cancelled);assert(b.runs==1&&b.stops==2);}
    {Mailbox m;B b;b.stop_ok=false;auto t=m.submit(cmd());assert(m.worker_once(b));assert(m.collect(t)->result==Result::stop_failed);assert(!m.quiescent()&&!m.submit(cmd()));}
    {Mailbox m;B b;S s;Supervisor sup(m,s);assert(sup.start(cmd(),10));sup.tick(20);assert(s.ticks==1&&!sup.can_release_drive());assert(m.worker_once(b));sup.tick(30);assert(sup.state()==State::complete&&sup.can_release_drive());assert(sup.candidate_arrival({-12,12,315}));assert(!sup.candidate_arrival({0,0,0}));}
    {Mailbox m;B b;S s;Supervisor sup(m,s);auto c=cmd();c.intent=Intent::transit;c.min_speed=20;c.early_exit=3;assert(sup.start(c,10));assert(m.worker_once(b));sup.tick(20);assert(sup.state()==State::complete&&!sup.candidate_arrival({-12,12,315}));}
    // Real host concurrency: worker held inside native stand-in; supervisor services,
    // cancels on mechanism failure, but no drive release before actual worker return.
    {Mailbox m;B b;b.release=false;S s;Supervisor sup(m,s);assert(sup.start(cmd(),0));std::thread w([&]{assert(m.worker_once(b));});while(!b.entered.load())std::this_thread::yield();sup.tick(10);assert(s.ticks==1);s.healthy=false;sup.tick(20);assert(sup.state()==State::draining&&s.stops==1&&!sup.can_release_drive());sup.tick(30);assert(!m.quiescent());b.release=true;w.join();assert(!m.quiescent());sup.tick(40);assert(m.quiescent()&&sup.state()==State::fault&&!sup.can_release_drive()&&!sup.candidate_arrival({-12,12,315}));}
    {Mailbox m;B b;S s;Supervisor sup(m,s);assert(sup.start(cmd(),0));s.enabled=false;sup.tick(10);assert(sup.reason()==Reason::mode);assert(m.worker_once(b)&&b.runs==0);sup.tick(20);assert(sup.state()==State::fault);}
    {Mailbox m;B b;S s;Supervisor sup(m,s);auto c=cmd();c.timeout_ms=40;assert(sup.start(c,0));sup.tick(40);assert(sup.reason()==Reason::deadline);assert(m.worker_once(b));sup.tick(50);assert(sup.state()==State::fault);}
    {Mailbox m;B b;S s;Supervisor sup(m,s);assert(sup.start(cmd(),0));sup.tick(101);assert(sup.reason()==Reason::gap);assert(m.worker_once(b));sup.tick(110);assert(sup.state()==State::fault);}
    {Mailbox m;B b;S s;Supervisor sup(m,s);assert(sup.start(cmd(),0));b.run_ok=false;assert(m.worker_once(b));sup.tick(10);assert(sup.reason()==Reason::backend&&!sup.can_release_drive());}
    {Mailbox m;B b;S s;Supervisor sup(m,s);assert(sup.start(cmd(),0));b.stop_ok=false;assert(m.worker_once(b));sup.tick(10);assert(sup.reason()==Reason::stop&&!m.quiescent());}
    {Mailbox m;B b;S s;Supervisor sup(m,s);assert(sup.start(cmd(),0));s.stop_ok=false;sup.cancel();assert(!sup.mechanism_stop_ack());assert(m.worker_once(b));sup.tick(10);assert(sup.state()==State::fault);}
    std::cout<<"PASS: 12 native motion scenarios (one real host-thread test)\n";
}
