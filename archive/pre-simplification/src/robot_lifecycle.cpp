#include "robot_lifecycle.hpp"
namespace robot::lifecycle {
namespace {
bool qualified(Qualification q){
    const auto& m=q.mechanisms;
    return q.drive_mapping&&q.encoder_scale&&q.exclusive_driver_only&&m.home_confirmed&&
           m.lift_limits&&m.lift_feedback&&m.claw_polarity&&m.toggle_direction;
}
mechanisms::Mode mechanism_mode(driver::Mode m){
    if(m.disabled)return mechanisms::Mode::disabled;
    return m.autonomous?mechanisms::Mode::autonomous:mechanisms::Mode::driver;
}
bool driver_mode(driver::Mode m){return !m.disabled&&!m.autonomous;}
}
bool DriverOnlyRuntime::modes_match(driver::Mode m){return mech_hw_.mode()==mechanism_mode(m);}
bool DriverOnlyRuntime::initialize(Qualification q){
    if(state_!=State::uninitialized||startup_attempted_)return false;
    if(!qualified(q)){reason_=Reason::unqualified;return false;}
    const auto m=drive_.mode();
    if(!m.disabled||!modes_match(m)){reason_=Reason::startup_mode;return false;}
    startup_attempted_=true;
    // Even on a failed zero attempt, try the brake command. No other writer exists by contract.
    const bool zero=drive_.write_mv({0,0});const bool brake=drive_.set_brake(driver::Brake::brake);
    if(!zero||!brake)return fail(Reason::startup_failure);
    // Explicitly verify scale-compatible, finite signed first-motor readings BEFORE resetting P16.
    const auto feedback=drive_.read_feedback();
    const auto now=drive_.mode();
    if(!driver::normalize(feedback,now.uptime_ms)||!now.disabled||!modes_match(now))return fail(Reason::startup_failure);
    mech_attempted_=true;
    if(!mech_.initialize_once(q.mechanisms,now.uptime_ms))return fail(Reason::startup_failure);
    const auto end=drive_.mode();
    if(!end.disabled||!modes_match(end))return fail(Reason::startup_mode);
    initialized_ms_=last_tick_=end.uptime_ms;state_=State::idle;reason_=Reason::none;return true;
}
bool DriverOnlyRuntime::stop_outputs(){
    // Safe ONLY because this runtime never starts or shares a navigation writer.
    // Attempt independent stops even when one fails; never reopen ownership on failure.
    bool session_ok=true;
    if(lease_&&owner_.owns(lease_)){
        session_ok=driver_session_.stop(lease_);
        if(owner_.owns(lease_)){owner_.release_driver(lease_,false);session_ok=false;}
    }
    lease_=0;
    const bool zero=drive_.write_mv({0,0});
    const bool brake=drive_.set_brake(driver::Brake::brake);
    const bool mech_ok=!mech_attempted_||mech_.stop();
    cleanup_confirmed_=session_ok&&zero&&brake&&mech_ok;
    return cleanup_confirmed_;
}
bool DriverOnlyRuntime::fail(Reason r){
    state_=State::fault;reason_=r;
    if(startup_attempted_)stop_outputs();
    return false;
}
bool DriverOnlyRuntime::start_driver(driver::Mode m){
    // This is an absence acknowledgement, NOT an acknowledgement from LemLib.
    // This class MUST NOT be used after a native motion worker has been constructed.
    lease_=owner_.request_quiescence();
    if(!lease_||!owner_.acknowledge_quiescence(lease_)||!owner_.grant_driver(lease_,m))return fail(Reason::ownership);
    if(!driver_session_.begin(lease_,true))return fail(Reason::driver_failure);
    const auto now=drive_.mode();
    if(!driver_mode(now)||!modes_match(now))return fail(Reason::mode_mismatch);
    if(!mech_.begin(mechanisms::Mode::driver,now.uptime_ms))return fail(Reason::mechanism_failure);
    last_tick_=now.uptime_ms;state_=State::driver;return true;
}
bool DriverOnlyRuntime::tick(){
    if(state_==State::uninitialized||state_==State::fault||state_==State::halted)return false;
    const auto m=drive_.mode();
    if(!modes_match(m))return fail(Reason::mode_mismatch);
    if(!driver_mode(m)){
        // Autonomous is intentionally inert. Clean driver exit stops all motors; claw unchanged.
        if(state_==State::driver){if(!stop_outputs())return fail(Reason::stop_failure);state_=State::idle;}
        return true;
    }
    if(state_==State::idle){
        if(m.uptime_ms<driver::startup_inhibit_ms||m.uptime_ms-initialized_ms_<driver::startup_inhibit_ms)return true;
        return start_driver(m); // no nonzero commands until the NEXT service call
    }
    if(m.uptime_ms-last_tick_>mechanisms::config::update_gap_ms)return fail(Reason::update_gap);
    const auto buttons=buttons_.read();
    if(!buttons)return fail(Reason::input_failure);
    const auto before=drive_.mode();
    if(!driver_mode(before)||!modes_match(before))return fail(Reason::mode_mismatch);
    if(before.uptime_ms-last_tick_>mechanisms::config::update_gap_ms)return fail(Reason::update_gap);
    if(!driver_session_.tick(lease_))return fail(Reason::driver_failure);
    const auto mid=drive_.mode();
    if(!driver_mode(mid)||!modes_match(mid))return fail(Reason::mode_mismatch);
    if(mid.uptime_ms-last_tick_>mechanisms::config::update_gap_ms)return fail(Reason::update_gap);
    if(!mech_.driver_tick(*buttons,mid.uptime_ms))return fail(Reason::mechanism_failure);
    const auto result=mech_.status().lift.result;
    if(result==mechanisms::LiftResult::timeout||result==mechanisms::LiftResult::update_gap)return fail(Reason::mechanism_failure);
    const auto end=drive_.mode();
    if(!driver_mode(end)||!modes_match(end))return fail(Reason::mode_mismatch);
    if(end.uptime_ms-last_tick_>mechanisms::config::update_gap_ms)return fail(Reason::update_gap);
    last_tick_=end.uptime_ms;return true;
}
bool DriverOnlyRuntime::halt(){
    if(!startup_attempted_){state_=State::halted;return true;}
    const bool ok=stop_outputs();
    if(!ok){if(state_!=State::fault)reason_=Reason::stop_failure;state_=State::fault;return false;}
    if(state_!=State::fault)state_=State::halted;
    return state_==State::halted;
}
Status DriverOnlyRuntime::status()const{return {state_,reason_,driver_session_.fault(),mech_.status(),cleanup_confirmed_};}
} // namespace robot::lifecycle
