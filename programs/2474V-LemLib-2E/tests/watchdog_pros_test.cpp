#include "integrated_pros.hpp"
#include "pros/device.h"
#include "pros/imu.h"
#include <cassert>
#include <iostream>
namespace i=robot::integration;namespace n=robot::navigation;
int main(){
    pros::MotorGroup left({-6,4}),right({-3,2});i::NativeReservation lease;i::OutputInterlock gate;i::ProsOutputWait wait;assert(gate.arm(pros::millis()));i::ProsNativeEnvironment env(lease,left,right,gate,wait);lemlib::Chassis chassis;i::ProsNativeInvoker invoke(chassis);i::GuardedBackend backend(lease,env,invoke);
    assert(!env.owns_output()&&!env.move(n::Side::left,40));assert(env.register_worker());assert(!env.register_worker());lease.held=true;lease.submitted_ms=pros::millis();assert(env.owns_output()&&env.healthy());pros::c::current_task=reinterpret_cast<void*>(2);assert(!env.owns_output()&&!env.zero(n::Side::left));pros::c::current_task=reinterpret_cast<void*>(1);
    pros::competition::disabled=0;pros::competition::autonomous=1;n::Command c;c.kind=n::Kind::point;c.max_speed=40;c.timeout_ms=500;std::atomic<bool> cancelled{false};assert(backend.execute(c,cancelled));assert(backend.stop());assert(chassis.calls==1);assert(left.writes.front()==40&&right.writes.front()==-20);assert(left.writes.back()==0&&right.writes.back()==0);
    pros::c::missing=7;assert(!env.healthy());assert(!backend.execute(c,cancelled));assert(backend.stop());pros::c::missing=0;pros::c::status=pros::E_IMU_STATUS_CALIBRATING;assert(!env.healthy());pros::c::status=pros::E_IMU_STATUS_READY;
    lease.submitted_ms=pros::millis()-500;assert(!backend.execute(c,cancelled));assert(backend.stop());lease.submitted_ms=pros::millis();c.kind=n::Kind::swing;int calls=chassis.calls;assert(!backend.execute(c,cancelled)&&chassis.calls==calls);assert(backend.stop());
    // Exercise actual composition and worker-ready gate with a single mocked worker cycle.
    pros::competition::disabled=1;pros::competition::autonomous=0;
    pros::Controller controller;const std::uint32_t epoch=1;
    pros::Motor top(13),middle(14),lower(15),toggle(-19);pros::Rotation sensor(16);
    i::ProsIntegratedRuntime rt(chassis,left,right,controller,epoch,top,middle,lower,sensor,toggle);
    assert(!rt.start_worker()&&!rt.initialize({})&&!rt.tick());
    assert(rt.initialize({true,true,true,true,true,true,{true,true,true,true,true}}));
    assert(sensor.resets==1&&rt.start_worker()&&!rt.start_worker());
    assert(!rt.tick()); // task created but not yet registered
    pros::delays=0;try{i::ProsIntegratedRuntime::worker_entry(&rt);}catch(const pros::StopMockLoop&){}
    assert(rt.tick());
    pros::clock_ms+=100;
    pros::delays=0;try{i::ProsIntegratedRuntime::watchdog_entry(&rt);}catch(const pros::StopMockLoop&){}
    assert(rt.safety_fault()==i::OutputInterlock::Fault::heartbeat&&rt.emergency_zero_ack());
    assert(!rt.tick()&&!rt.submit(c));
    assert(left.writes.back()==0&&right.writes.back()==0&&top.last==0&&middle.last==0&&lower.last==0&&toggle.last==0);
    std::cout<<"PASS: simulated PROS task identity, signed groups, guarded synchronous invocation, tracker/IMU health and deadline\n";
}
