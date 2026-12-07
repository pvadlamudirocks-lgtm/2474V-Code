#include "integrated_runtime.hpp"
namespace robot::integration {
namespace n=navigation;namespace m=mechanisms;namespace d=driver;
bool GuardedBackend::execute(const n::Command& c,const std::atomic<bool>& cancel){
    if(poisoned_||!lease_.held.load(std::memory_order_acquire)||!env_.owns_output()||!n::valid(c)||c.kind==n::Kind::swing)return false;
    guard_.emplace(c,cancel,env_,lease_.submitted_ms.load(std::memory_order_acquire));
    auto& g=*guard_;
    if(!n::bind_native_output(g)){poisoned_=true;return false;}
    // Protected archive hooks enter/check/pair/finish. No native cancel flag or
    // queue APIs are called across tasks. The guard stays bound until actual return.
    invoker_.invoke(c);
    const bool clean=g.complete_clean();
    // If native returns before its finish hook (e.g. wrong archive), fail closed.
    const bool finished=g.finish();
    if(!g.stop_confirmed())poisoned_=true;
    if(!n::unbind_native_output(g))poisoned_=true;
    return clean&&finished&&!poisoned_;
}
bool GuardedBackend::stop(){
    if(!lease_.held.load(std::memory_order_acquire)||!env_.owns_output())return false;
    const bool l=env_.zero(n::Side::left);const bool r=env_.owns_output()&&env_.zero(n::Side::right);
    if(!l||!r)poisoned_=true;
    return !poisoned_;
}
namespace {m::Mode desired(d::Mode s){return s.disabled?m::Mode::disabled:s.autonomous?m::Mode::autonomous:m::Mode::driver;}}
bool Runtime::matching(d::Mode s)const{return desired(s)==hw_.mode();}
bool Runtime::initialize(Qualification q){
    if(attempted_||state_!=State::uninitialized||lease_.held.load())return false;
    const auto& k=q.mechanisms;
    if(!q.drive_mapping||!q.encoder_scale||!q.geometry||!q.odom||!q.pids||!q.protected_archive||!k.home_confirmed||!k.lift_limits||!k.lift_feedback||!k.claw_polarity||!k.toggle_direction)return false;
    const auto s=drive_.mode();if(!s.disabled||!matching(s))return false;
    attempted_=true;
    const bool z=drive_.write_mv({0,0}),b=drive_.set_brake(d::Brake::brake);
    if(!z||!b)return fault();
    const auto f=drive_.read_feedback();const auto next=drive_.mode();
    if(!next.disabled||!matching(next)||!d::normalize(f,next.uptime_ms))return fault();
    mech_attempted_=true;if(!mech_.initialize_once(k,next.uptime_ms))return fault();
    const auto end=drive_.mode();if(!end.disabled||!matching(end))return fault();
    initialized_=last_=end.uptime_ms;state_=State::idle;return true;
}
bool Runtime::stop_idle_outputs(){
    // Never write drivetrain from the supervisor while the native worker holds a reservation.
    if(lease_.held.load(std::memory_order_acquire)||!box_.quiescent())return false;
    bool session_ok=true;
    if(driver_ticket_&&driver_owner_.owns(driver_ticket_)){
        session_ok=driver_.stop(driver_ticket_);
        if(driver_owner_.owns(driver_ticket_)){driver_owner_.release_driver(driver_ticket_,false);session_ok=false;}
    }
    driver_ticket_=0;
    const bool z=drive_.write_mv({0,0}),b=drive_.set_brake(d::Brake::brake),m_ok=!mech_attempted_||mech_.stop();
    return session_ok&&z&&b&&m_ok;
}
bool Runtime::fault(){
    arrival_current_=false;
    if(lease_.held.load(std::memory_order_acquire)){
        supervisor_.cancel();if(mech_attempted_)mech_.stop();state_=State::draining;return false;
    }
    if(attempted_)stop_idle_outputs();
    state_=State::fault;return false;
}
bool Runtime::leave_mode(){arrival_current_=false;if(!stop_idle_outputs()){state_=State::fault;return false;}state_=State::idle;return true;}
bool Runtime::tick(){
    if(state_==State::uninitialized||state_==State::fault)return false;
    auto s=drive_.mode();
    if(state_==State::draining){
        supervisor_.tick(s.uptime_ms);
        if(box_.quiescent()){lease_.held.store(false,std::memory_order_release);state_=State::fault;}
        // If stop failed mailbox is poisoned: retain reservation and inhibit forever.
        else if(supervisor_.state()==n::State::fault)state_=State::fault;
        return false;
    }
    if(!matching(s))return fault();
    if((state_==State::driver||state_==State::autonomous)&&s.uptime_ms-last_>m::config::update_gap_ms)return fault();
    if(state_==State::autonomous&&lease_.held.load(std::memory_order_acquire)){
        supervisor_.tick(s.uptime_ms);
        if(supervisor_.state()==n::State::complete){
            if(!box_.quiescent())return fault();
            lease_.held.store(false,std::memory_order_release);
            arrival_current_=desired(drive_.mode())==m::Mode::autonomous;
        }else if(supervisor_.state()==n::State::draining||supervisor_.state()==n::State::fault){
            if(box_.quiescent()){lease_.held.store(false,std::memory_order_release);state_=State::fault;}
            else state_=supervisor_.state()==n::State::fault?State::fault:State::draining;
            return false;
        }
        last_=s.uptime_ms;return true; // completion does not authorize scoring or driver yet
    }
    const auto mode=desired(s);
    if((state_==State::driver&&mode!=m::Mode::driver)||(state_==State::autonomous&&mode!=m::Mode::autonomous))return leave_mode();
    if(state_==State::idle){
        if(mode==m::Mode::disabled||s.uptime_ms-initialized_<d::startup_inhibit_ms)return true;
        if(!box_.quiescent()||lease_.held.load())return fault();
        if(mode==m::Mode::driver){
            driver_ticket_=driver_owner_.request_quiescence();
            if(!driver_ticket_||!driver_owner_.acknowledge_quiescence(driver_ticket_)||!driver_owner_.grant_driver(driver_ticket_,s)||!driver_.begin(driver_ticket_,true))return fault();
        }
        const auto now=drive_.mode();if(desired(now)!=mode||!matching(now)||!mech_.begin(mode,now.uptime_ms))return fault();
        last_=now.uptime_ms;state_=mode==m::Mode::driver?State::driver:State::autonomous;return true;
    }
    if(state_==State::driver){
        auto input=buttons_.read();if(!input||!driver_.tick(driver_ticket_))return fault();
        s=drive_.mode();if(desired(s)!=m::Mode::driver||!matching(s)||s.uptime_ms-last_>m::config::update_gap_ms||!mech_.driver_tick(*input,s.uptime_ms))return fault();
        const auto result=mech_.status().lift.result;if(result==m::LiftResult::timeout||result==m::LiftResult::update_gap)return fault();
    }else if(state_==State::autonomous){if(!mech_.auton_tick(s.uptime_ms))return fault();}
    const auto end=drive_.mode();if(desired(end)!=mode||!matching(end)||end.uptime_ms-last_>m::config::update_gap_ms)return fault();
    last_=end.uptime_ms;return true;
}
bool Runtime::submit(n::Command c){
    const auto s=drive_.mode();
    if(state_!=State::autonomous||desired(s)!=m::Mode::autonomous||!matching(s)||s.uptime_ms-last_>m::config::update_gap_ms||lease_.held.load()||!box_.quiescent()||!n::valid(c)||c.kind==n::Kind::swing)return false;
    // Publish timestamp before pending is visible to the worker. Never reset
    // this deadline at worker entry, even if scheduling was delayed.
    arrival_current_=false;
    lease_.submitted_ms.store(s.uptime_ms,std::memory_order_relaxed);
    lease_.held.store(true,std::memory_order_release);
    if(!supervisor_.start(c,s.uptime_ms)){lease_.held.store(false,std::memory_order_release);return false;}
    return true;
}
bool Runtime::lift_target(double deg,std::uint32_t timeout,m::Finish finish){
    const auto s=drive_.mode();return state_==State::autonomous&&desired(s)==m::Mode::autonomous&&matching(s)&&s.uptime_ms-last_<=m::config::update_gap_ms&&mech_.auton_target(deg,timeout,finish,s.uptime_ms);
}
}
