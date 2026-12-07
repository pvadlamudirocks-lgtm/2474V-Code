#include "phase6e1.hpp"
#include "commissioning_6c.hpp"
#include "native_pid_trace.hpp"
#include "native_output_guard.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>
using namespace robot::commissioning;
namespace n=robot::navigation;
// LemLib v0.5.6 PID implementation, independent of hardware; identical formula.
namespace lemlib {
PID::PID(float p,float i,float d,float w,bool flip):kP(p),kI(i),kD(d),windupRange(w),signFlipReset(flip){}
float PID::update(float e){integral+=e;if(((e>0)-(e<0))!=((prevError>0)-(prevError<0))&&signFlipReset)integral=0;if(std::fabs(e)>windupRange&&windupRange!=0)integral=0;float derivative=e-prevError;prevError=e;return e*kP+integral*kI+derivative*kD;}
void PID::reset(){integral=prevError=0;}
}
struct Env:n::OutputEnvironment{
    bool owner=true,held=true,enabled=true,health=true;unsigned faults=0,now=0;int read_error=0;bool release_after_left=false;
    std::vector<int> outputs;bool owns_output()override{return owner;}std::uint32_t now_ms()override{return now;}
    bool autonomous_enabled()override{return enabled&&held;}
    bool healthy()override{return health&&phase6e1::motor_fault_clear(faults,read_error);}
    bool move(n::Side side,int cmd)override{outputs.push_back(cmd);if(side==n::Side::left&&release_after_left)held=false;return true;}
    bool zero(n::Side)override{outputs.push_back(0);return true;}
};
int main(){
    auto c=phase6c::preset(1);assert(c.kind==n::Kind::point&&c.x==0&&c.y==24&&c.heading==0&&c.max_speed==30&&c.timeout_ms==4000&&c.min_speed==0&&c.early_exit==0&&c.forwards);
    phase6e1::Trigger trigger;assert(!trigger.step(true,true));assert(!trigger.step(true,false));assert(trigger.step(true,true));assert(!trigger.step(true,true));assert(!trigger.step(true,false));assert(!trigger.step(true,true));
    phase6e1::Trigger unsafe;assert(!unsafe.step(true,false));assert(!unsafe.step(false,true));assert(!unsafe.step(true,true));assert(!unsafe.step(true,false));assert(unsafe.step(true,true));
    assert(phase6e1::start_pose_ok(0,0,0));assert(!phase6e1::start_pose_ok(.26,0,0));assert(!phase6e1::start_pose_ok(0,0,1.1));assert(!phase6e1::start_pose_ok(NAN,0,0));
    for(unsigned bits:{1u,2u,4u,8u,64u,0x7fffffffu,0xffffffffu}){assert(!phase6e1::motor_fault_clear(bits,0));Env e;e.faults=bits;std::atomic<bool> cancel=false;n::NativeOutputGuard guard(c,cancel,e,0);assert(!guard.enter(n::Kind::point,30,4000,false));guard.finish();for(int out:e.outputs)assert(out==0);}
    assert(!phase6e1::motor_fault_clear(0,5));
    for(int stop=0;stop<5;++stop){Env e;std::atomic<bool> cancel=false;n::NativeOutputGuard guard(c,cancel,e,0);assert(guard.enter(n::Kind::point,30,4000,false));assert(guard.pair(127,-127));assert(e.outputs[0]==30&&e.outputs[1]==-30);e.outputs.clear();
        if(stop==0)e.held=false;if(stop==1)e.enabled=false;if(stop==2)e.faults=2;if(stop==3)e.now=4000;if(stop==4)cancel=true;
        assert(!guard.pair(30,30));for(int out:e.outputs)assert(out==0);assert(guard.stop_confirmed()==false);guard.finish();assert(guard.stop_confirmed());}
    {Env e;e.release_after_left=true;std::atomic<bool> cancel=false;n::NativeOutputGuard guard(c,cancel,e,0);assert(guard.enter(n::Kind::point,30,4000,false));assert(!guard.pair(30,30));assert(e.outputs.size()==3&&e.outputs[0]==30&&e.outputs[1]==0&&e.outputs[2]==0);}
    phase6e1::Metrics m;m.reset(100);m.sample(0,0,0,100);assert(m.error==24&&!m.settled);m.sample(0,23.6,0,200);m.sample(0,23.6,0,349);assert(!m.settled);m.sample(0,23.6,0,350);assert(m.settled&&m.settled_ms==250);m.sample(1,24,0,400);assert(m.error==1&&m.x==1);
    m.reset(0xfffffff0u);m.sample(0,24,0,0xfffffff0u);m.sample(0,24,0,0x86u);assert(m.settled&&m.settled_ms==150);
    lemlib::PID pid(4,0,12);PidTrace trace;pid.reset();for(float e:{24.f,23.f,12.f,.4f,-.1f,0.f}){const float actual=pid.update(e);trace.sample(pid);assert(trace.raw_reconstructed==actual&&trace.error==e);}assert(trace.samples==6);
    lemlib::PID ang(1.5f,0,8);PidTrace a;for(float e:{0.f,-1.f,1.f,0.f}){float actual=ang.update(e);a.sample(ang);assert(a.raw_reconstructed==actual);}
    std::cout<<"PASS Phase 6E.1 preset, one-shot R2, unsafe press/release, strict faults, deadline/cancel/mode, between-side release, settle wraparound and read-only PID reconstruction\n";
}
