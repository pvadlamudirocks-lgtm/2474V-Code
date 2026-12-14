#pragma once
#include "integrated_runtime.hpp"
#include "interlocked_hardware.hpp"
#include "native_motion_lemlib.hpp"
#include "lifecycle_pros.hpp"
#include "pros/rtos.h"
namespace robot::integration {
class ProsOutputWait final:public OutputWait { public:void pause()override; };
class ProsNativeEnvironment final:public navigation::OutputEnvironment {
public:
    ProsNativeEnvironment(NativeReservation& lease,pros::MotorGroup& left,pros::MotorGroup& right,OutputInterlock& gate,OutputWait& wait):lease_(lease),left_(left),right_(right),gate_(gate),wait_(wait){}
    bool register_worker(); // only the persistent worker, once per boot
    bool owns_output()override;
    std::uint32_t now_ms()override;
    bool autonomous_enabled()override;
    bool healthy()override;
    bool move(navigation::Side side,int command)override;
    bool zero(navigation::Side side)override;
private:
    NativeReservation& lease_;pros::MotorGroup &left_,&right_;
    OutputInterlock& gate_;OutputWait& wait_;
    std::atomic<pros::task_t> worker_{nullptr};
};
class ProsNativeInvoker final:public NativeInvoker {
public:
    explicit ProsNativeInvoker(lemlib::Chassis& chassis):chassis_(chassis){}
    void invoke(const navigation::Command&)override;
private:lemlib::Chassis& chassis_;
};
// Build-review composition only. No device constructors, calibration, or task
// creation in constructor. Must borrow SAME groups used by the chassis.
// Future reviewed persistent owner must keep these objects alive permanently.
class ProsIntegratedRuntime final {
public:
    ProsIntegratedRuntime(lemlib::Chassis& chassis,pros::MotorGroup& left,pros::MotorGroup& right,
        pros::Controller& controller,const std::uint32_t& epoch,pros::Motor& top,pros::Motor& middle,
        pros::Motor& lower,pros::Rotation& sensor,pros::Motor& toggle)
      :raw_drive_(left,right,controller,epoch),raw_hw_(top,middle,lower,sensor,toggle),
       drive_(raw_drive_,gate_,wait_),hw_(raw_hw_,gate_,wait_),buttons_(controller),
       env_(reservation_,left,right,gate_,wait_),invoker_(chassis),runtime_(drive_,hw_,buttons_,reservation_,env_,invoker_){}
    ProsIntegratedRuntime(const ProsIntegratedRuntime&)=delete;ProsIntegratedRuntime& operator=(const ProsIntegratedRuntime&)=delete;
    bool initialize(Qualification q);
    bool start_worker(); // disabled, initialized, one attempt only; no caller in passive main
    bool tick();
    bool submit(navigation::Command c);
    bool lift_target(double deg,std::uint32_t timeout,mechanisms::Finish f){return gate_.permitted()&&worker_started_&&ready_.load(std::memory_order_acquire)&&runtime_.lift_target(deg,timeout,f);}
    State state()const{return runtime_.state();}
    OutputInterlock::Fault safety_fault()const{return gate_.fault();}
    bool emergency_zero_ack()const{return zero_ack_.load(std::memory_order_acquire);}
    static void watchdog_entry(void* self);
    static void worker_entry(void* self); // future persistent worker; never delete while running
private:
    OutputInterlock gate_;ProsOutputWait wait_;
    NativeReservation reservation_{};driver::ProsHardware raw_drive_;mechanisms::ProsHardware raw_hw_;
    InterlockedDrive drive_;InterlockedMechanisms hw_;lifecycle::ProsButtons buttons_;
    ProsNativeEnvironment env_;ProsNativeInvoker invoker_;Runtime runtime_;
    std::atomic<bool> watchdog_ready_{false},zero_ack_{false};
    bool boot_attempted_=false,shutdown_requested_=false;
    pros::task_t watchdog_handle_=nullptr;
    std::atomic<bool> ready_{false};bool worker_attempted_=false,worker_started_=false;pros::task_t worker_handle_=nullptr;
};
}
