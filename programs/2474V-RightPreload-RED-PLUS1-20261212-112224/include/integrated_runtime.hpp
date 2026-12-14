#pragma once
#include "native_output_guard.hpp"
#include "native_mechanism_service.hpp"
#include "robot_lifecycle.hpp"
#include <atomic>
#include <optional>
namespace robot::integration {
// Only the serialized supervisor changes reservation and timestamp. The
// mailbox's release/acquire publication orders the submitted command itself.
struct NativeReservation {
    std::atomic<bool> held{false};
    std::atomic<std::uint32_t> submitted_ms{0};
};
class NativeInvoker {
public:
    virtual ~NativeInvoker()=default;
    virtual void invoke(const navigation::Command& c)=0; // only synchronous protected methods
};
// Persistent worker only. A failed unbind/stop poisons this backend; do not
// destroy its storage or let another writer take ownership after such a fault.
class GuardedBackend final: public navigation::Backend {
public:
    GuardedBackend(NativeReservation& lease,navigation::OutputEnvironment& env,NativeInvoker& invoker)
      :lease_(lease),env_(env),invoker_(invoker){}
    bool execute(const navigation::Command&,const std::atomic<bool>&) override;
    bool stop() override;
private:
    NativeReservation& lease_;navigation::OutputEnvironment& env_;NativeInvoker& invoker_;
    std::optional<navigation::NativeOutputGuard> guard_;
    bool poisoned_=false;
};
struct Qualification {
    bool drive_mapping=false,encoder_scale=false,geometry=false,odom=false,pids=false,protected_archive=false;
    mechanisms::Qualification mechanisms{};
};
enum class State { uninitialized,idle,driver,autonomous,draining,fault };
// One supervisor owns all methods except worker_once; exactly one persistent
// worker calls worker_once. A fault requires reboot, including clean cancellation.
// No competition callback or native async task can write the drivetrain.
class Runtime final {
public:
    Runtime(driver::Hardware& drive, mechanisms::Hardware& hw,lifecycle::Buttons& buttons,
            NativeReservation& lease,navigation::OutputEnvironment& env,NativeInvoker& invoker)
      :drive_(drive),hw_(hw),buttons_(buttons),lease_(lease),driver_(driver_owner_,drive),mech_(hw),
       service_(mech_,hw),supervisor_(box_,service_),backend_(lease,env,invoker){}
    Runtime(const Runtime&)=delete;Runtime& operator=(const Runtime&)=delete;
    bool initialize(Qualification q);
    bool tick();
    bool shutdown(){return fault();} // serialized supervisor only, drain via tick()
    bool native_reserved()const{return lease_.held.load(std::memory_order_acquire);}
    bool submit(navigation::Command c);
    bool worker_once(){return box_.worker_once(backend_);}
    bool candidate_arrival(navigation::Pose p)const{return arrival_current_&&state_==State::autonomous&&!lease_.held.load()&&supervisor_.candidate_arrival(p);}
    // Future reviewed route may raise/lower lift; no raw claw release exposed.
    bool lift_target(double deg,std::uint32_t timeout,mechanisms::Finish finish);
    State state()const{return state_;}
    navigation::State motion_state()const{return supervisor_.state();}
    mechanisms::Status mechanism_status()const{return mech_.status();}
private:
    bool matching(driver::Mode m)const;
    bool stop_idle_outputs();
    bool fault();
    bool leave_mode();
    driver::Hardware& drive_;mechanisms::Hardware& hw_;lifecycle::Buttons& buttons_;NativeReservation& lease_;
    driver::Ownership driver_owner_;driver::Session driver_;mechanisms::Mechanisms mech_;
    navigation::MechanismService service_;navigation::Mailbox box_;navigation::Supervisor supervisor_;GuardedBackend backend_;
    State state_=State::uninitialized;driver::Ticket driver_ticket_=0;
    bool attempted_=false,mech_attempted_=false,arrival_current_=false;std::uint32_t initialized_=0,last_=0;
};
}
