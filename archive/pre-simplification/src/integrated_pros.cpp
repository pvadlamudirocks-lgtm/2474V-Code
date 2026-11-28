#include "integrated_pros.hpp"
#include "imu_readiness.hpp"
#include "pros/rtos.hpp"
#include "robot_config.hpp"
#include "pros/device.h"
#include "pros/rotation.h"
#include "pros/imu.h"
#include "pros/error.h"
#include <cerrno>
#include <cmath>
#include <new>
namespace robot::integration {
namespace n=navigation;namespace r=robot_config;
void ProsOutputWait::pause(){pros::delay(2);}
bool ProsNativeEnvironment::register_worker(){
    auto self=pros::c::task_get_current();pros::task_t expected=nullptr;
    return self&&worker_.compare_exchange_strong(expected,self,std::memory_order_acq_rel);
}
bool ProsNativeEnvironment::owns_output(){const auto worker=worker_.load(std::memory_order_acquire);return worker&&worker==pros::c::task_get_current()&&lease_.held.load(std::memory_order_acquire);}
std::uint32_t ProsNativeEnvironment::now_ms(){return pros::millis();}
bool ProsNativeEnvironment::autonomous_enabled(){return gate_.permitted()&&!pros::competition::is_disabled()&&pros::competition::is_autonomous();}
namespace {
bool present(int p,pros::c::v5_device_e_t type){errno=0;const auto v=pros::c::get_plugged_type(static_cast<std::uint8_t>(p<0?-p:p));return errno==0&&v==type;}
template<typename Ports> bool group_ok(pros::MotorGroup& group,const Ports& ports){
    if(group.size()!=static_cast<int>(ports.size()))return false;
    for(std::uint8_t i=0;i<ports.size();++i){
        if(!present(ports[i],pros::c::E_DEVICE_MOTOR))return false;
        errno=0;const auto p=group.get_port(i);if(errno||p!=ports[i])return false;
        errno=0;const auto g=group.get_gearing(i);if(errno||g!=pros::MotorGears::blue)return false;
    }return true;
}
bool rotation_ok(int port){if(!present(port,pros::c::E_DEVICE_ROTATION))return false;errno=0;const auto p=pros::c::rotation_get_position(port);return !errno&&p!=PROS_ERR;}
}
bool ProsNativeEnvironment::healthy(){
    if(!owns_output()||!group_ok(left_,r::drive::left_ports)||!group_ok(right_,r::drive::right_ports)||
       !rotation_ok(r::odometry::vertical_port)||!rotation_ok(r::odometry::horizontal_port)||!present(r::odometry::imu_port,pros::c::E_DEVICE_IMU))return false;
    errno=0;const auto status=pros::c::imu_get_status(r::odometry::imu_port);
    if(errno||!robot::commissioning::imu_status_ready(static_cast<unsigned>(status)))return false;
    errno=0;const auto heading=pros::c::imu_get_rotation(r::odometry::imu_port);return !errno&&std::isfinite(heading);
}
bool ProsNativeEnvironment::move(n::Side side,int command){
    WriteLease l(gate_,wait_);
    if(!l||!owns_output()||!autonomous_enabled()||command< -127||command>127)return false;
    auto& group=side==n::Side::left?left_:right_;errno=0;
    const bool ok=group.move(command)==PROS_SUCCESS&&errno==0;
    if(!ok)gate_.trip(OutputInterlock::Fault::write);
    return ok;
}
bool ProsNativeEnvironment::zero(n::Side side){
    WriteLease l(gate_,wait_);
    if(!l||!owns_output())return false;
    auto& group=side==n::Side::left?left_:right_;errno=0;
    const bool ok=group.move_voltage(0)==PROS_SUCCESS&&errno==0;
    if(!ok)gate_.trip(OutputInterlock::Fault::write);
    return ok;
}
void ProsNativeInvoker::invoke(const n::Command& c){
    // Only called by GuardedBackend; reviewed archive mandatory. No direct
    // calls, native async, raw arcade, swing, follow or native cancel elsewhere.
    if(!n::valid(c)||!n::active_native_output())return;
    switch(c.kind){
    case n::Kind::point:chassis_.moveToPoint(c.x,c.y,c.timeout_ms,n::point_params(c),false);break;
    case n::Kind::pose:chassis_.moveToPose(c.x,c.y,c.heading,c.timeout_ms,n::pose_params(c),false);break;
    case n::Kind::turn:chassis_.turnToHeading(c.heading,c.timeout_ms,n::turn_params(c),false);break;
    case n::Kind::swing:break;
    }
}
bool ProsIntegratedRuntime::initialize(Qualification q){
    const auto& k=q.mechanisms;
    if(boot_attempted_||!pros::competition::is_disabled()||!q.drive_mapping||!q.encoder_scale||!q.geometry||!q.odom||!q.pids||!q.protected_archive||!k.home_confirmed||!k.lift_limits||!k.lift_feedback||!k.claw_polarity||!k.toggle_direction)return false;
    boot_attempted_=true;errno=0;
    watchdog_handle_=pros::c::task_create(watchdog_entry,this,TASK_PRIORITY_DEFAULT,TASK_STACK_DEPTH_DEFAULT,"Valkyrie watchdog");
    if(!watchdog_handle_||errno){gate_.trip(OutputInterlock::Fault::worker);return false;}
    const auto start=pros::millis();
    while(!watchdog_ready_.load(std::memory_order_acquire)&&pros::millis()-start<50u)pros::delay(2);
    if(!watchdog_ready_.load(std::memory_order_acquire)||!pros::competition::is_disabled()||!gate_.arm(pros::millis())){gate_.trip(OutputInterlock::Fault::worker);return false;}
    const bool ok=runtime_.initialize(q);
    if(!ok||!gate_.permitted()){gate_.trip(OutputInterlock::Fault::runtime);return false;}
    gate_.heartbeat(pros::millis());return true;
}
void ProsIntegratedRuntime::watchdog_entry(void* self){
    auto& rt=*static_cast<ProsIntegratedRuntime*>(self);
    rt.watchdog_ready_.store(true,std::memory_order_release);
    for(;;){
        rt.gate_.monitor(pros::millis());
        if(rt.gate_.armed()&&rt.gate_.fault()!=OutputInterlock::Fault::none){
            // Retry even after acknowledgement; raw outputs are zero-only, and
            // no driver handoff is permitted after this boot-lifetime latch.
            rt.zero_ack_.store(emergency_zero(rt.gate_,rt.raw_drive_,rt.raw_hw_),std::memory_order_release);
        }
        pros::delay(5);
    }
}
bool ProsIntegratedRuntime::tick(){
    if(!gate_.permitted()){
        if(gate_.armed()&&!shutdown_requested_){runtime_.shutdown();shutdown_requested_=true;}
        if(runtime_.state()==State::draining)runtime_.tick();
        return false;
    }
    if(!worker_started_||!ready_.load(std::memory_order_acquire))return false;
    const bool ok=runtime_.tick();
    if(!ok){gate_.trip(OutputInterlock::Fault::runtime);return false;}
    if(!runtime_.native_reserved())gate_.clear_deadline();
    gate_.heartbeat(pros::millis());return gate_.permitted();
}
bool ProsIntegratedRuntime::submit(n::Command c){
    if(!gate_.permitted()||!worker_started_||!ready_.load(std::memory_order_acquire)||!n::valid(c)||runtime_.native_reserved())return false;
    // Watchdog starts at submission (slightly earlier than the cold mailbox's
    // timestamp), so worker scheduling delay cannot extend the budget.
    gate_.deadline(pros::millis(),static_cast<std::uint32_t>(c.timeout_ms));
    if(!runtime_.submit(c)){gate_.clear_deadline();return false;}
    return true;
}
bool ProsIntegratedRuntime::start_worker(){
    if(!gate_.permitted()||worker_attempted_||runtime_.state()!=State::idle||!pros::competition::is_disabled())return false;
    worker_attempted_=true;errno=0;
    worker_handle_=pros::c::task_create(worker_entry,this,TASK_PRIORITY_DEFAULT,TASK_STACK_DEPTH_DEFAULT,"Valkyrie native");
    worker_started_=worker_handle_!=nullptr&&errno==0;
    if(!worker_started_)gate_.trip(OutputInterlock::Fault::worker);
    return worker_started_;
}
void ProsIntegratedRuntime::worker_entry(void* self){
    auto& rt=*static_cast<ProsIntegratedRuntime*>(self);
    if(!rt.env_.register_worker()){rt.gate_.trip(OutputInterlock::Fault::worker);return;}
    rt.ready_.store(true,std::memory_order_release);
    for(;;){rt.runtime_.worker_once();pros::delay(2);}
}
}
// Force-link roots for the isolated build only. No caller in main; NOT a live
// authorization path. The review script retains these and checks hot ELF symbols.
extern "C" bool valkyrie_native_review_tick(robot::integration::ProsIntegratedRuntime& rt,robot::integration::Qualification q,bool init){return init?rt.initialize(q):rt.tick();}
extern "C" bool valkyrie_native_review_submit(robot::integration::ProsIntegratedRuntime& rt,robot::navigation::Command c){return rt.submit(c);}
extern "C" void valkyrie_native_review_worker(void* rt){robot::integration::ProsIntegratedRuntime::worker_entry(rt);}
extern "C" bool valkyrie_native_review_lift(robot::integration::ProsIntegratedRuntime& rt,double deg,std::uint32_t timeout,robot::mechanisms::Finish f){return rt.lift_target(deg,timeout,f);}

extern "C" bool valkyrie_native_review_start_worker(robot::integration::ProsIntegratedRuntime& rt){return rt.start_worker();}
// Retain construction and vtables in the review ELF. Caller must provide
// persistent storage (never invoked by passive main). No automatic startup.
extern "C" robot::integration::ProsIntegratedRuntime* valkyrie_native_review_construct(
    void* storage,lemlib::Chassis& chassis,pros::MotorGroup& left,pros::MotorGroup& right,
    pros::Controller& controller,const std::uint32_t& epoch,pros::Motor& top,pros::Motor& middle,
    pros::Motor& lower,pros::Rotation& sensor,pros::Motor& toggle){
    return new(storage) robot::integration::ProsIntegratedRuntime(chassis,left,right,controller,epoch,top,middle,lower,sensor,toggle);
}
