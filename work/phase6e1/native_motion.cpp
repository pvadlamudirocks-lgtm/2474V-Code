#include "native_motion.hpp"
#include <cmath>
#include <limits>
namespace robot::navigation {
namespace {
bool real(float x){return std::isfinite(x);}
bool translation(Kind k){return k==Kind::point||k==Kind::pose;}
}
bool valid(const Command& c){
    if(c.kind!=Kind::point&&c.kind!=Kind::pose&&c.kind!=Kind::turn&&c.kind!=Kind::swing)return false;
    if(c.direction!=Direction::shortest&&c.direction!=Direction::clockwise&&c.direction!=Direction::counterclockwise)return false;
    if(c.intent!=Intent::settle&&c.intent!=Intent::transit)return false;
    if(!real(c.x)||!real(c.y)||!real(c.heading)||!real(c.early_exit)||!real(c.lead)||!real(c.horizontal_drift))return false;
    // Generous numeric guard, not field legality/clearance verification.
    if(std::fabs(c.x)>1000||std::fabs(c.y)>1000||std::fabs(c.heading)>360||c.timeout_ms<1||c.timeout_ms>5000)return false;
    if(c.max_speed<1||c.max_speed>127||c.min_speed<0||c.min_speed>c.max_speed||c.early_exit<0||c.lead<0||c.lead>1||c.horizontal_drift<0||c.horizontal_drift>15)return false;
    if(c.early_exit>(translation(c.kind)?144.0F:180.0F))return false;
    if(c.intent==Intent::settle&&(c.min_speed!=0||c.early_exit!=0))return false;
    if(c.intent==Intent::transit&&(c.min_speed==0||c.early_exit==0))return false;
    return true;
}
bool finite(Pose p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.heading);}
bool within(const Command& c,Pose p,double xy,double heading){
    if(!valid(c)||c.intent!=Intent::settle||!finite(p)||!std::isfinite(xy)||!std::isfinite(heading)||xy<=0||heading<=0||heading>180)return false;
    if(translation(c.kind)&&std::hypot(p.x-c.x,p.y-c.y)>xy)return false;
    if(c.kind!=Kind::point&&std::fabs(std::remainder(p.heading-c.heading,360.0))>heading)return false;
    return true;
}
std::uint32_t Mailbox::submit(const Command& c){
    if(!valid(c)||state_.load(std::memory_order_acquire)!=State::idle||generation_==std::numeric_limits<std::uint32_t>::max())return 0;
    command_=c; ++generation_; cancel_.store(false,std::memory_order_relaxed);
    state_.store(State::pending,std::memory_order_release); return generation_;
}
bool Mailbox::cancel(std::uint32_t t){
    if(!t||t!=generation_)return false;
    auto s=state_.load(std::memory_order_acquire);
    if(s==State::idle||s==State::poisoned)return false;
    // Worker may already be executing; cancellation is only a request.
    cancel_.store(true,std::memory_order_release);return true;
}
bool Mailbox::worker_once(Backend& b){
    auto expected=State::pending;
    if(!state_.compare_exchange_strong(expected,State::running,std::memory_order_acq_rel))return false;
    const auto t=generation_; const auto c=command_;
    bool executed=false;
    if(!cancel_.load(std::memory_order_acquire))executed=b.execute(c,cancel_);
    const bool stopped=b.stop();
    const auto result=!stopped?Result::stop_failed:cancel_.load(std::memory_order_acquire)?Result::cancelled:executed?Result::returned:Result::rejected;
    completion_={t,result};
    state_.store(State::done,std::memory_order_release);
    return true;
}
std::optional<Completion> Mailbox::collect(std::uint32_t t){
    if(!t||t!=generation_||state_.load(std::memory_order_acquire)!=State::done)return std::nullopt;
    auto c=completion_;
    if(cancel_.load(std::memory_order_acquire)&&c.result!=Result::stop_failed)c.result=Result::cancelled;
    state_.store(c.result==Result::stop_failed?State::poisoned:State::idle,std::memory_order_release);
    return c;
}
bool Mailbox::quiescent()const{return state_.load(std::memory_order_acquire)==State::idle;}
bool Supervisor::start(Command c,std::uint32_t now){
    if((state_!=State::idle&&state_!=State::complete)||!box_.quiescent())return false;
    if(!valid(c)){reason_=Reason::invalid_request;return false;}
    if(!service_.auton_enabled()){reason_=Reason::mode;return false;}
    const auto t=box_.submit(c);if(!t){reason_=Reason::backend;return false;}
    ticket_=t;command_=c;start_=last_=now;reason_=Reason::none;state_=State::active;return true;
}
void Supervisor::abort(Reason r){
    if(state_!=State::active)return;
    reason_=r;state_=State::draining;box_.cancel(ticket_);mechanism_stop_ack_=service_.stop_mechanisms();
}
void Supervisor::cancel(){abort(Reason::cancelled);}
void Supervisor::tick(std::uint32_t now){
    if(state_==State::active){
        if(!service_.auton_enabled())abort(Reason::mode);
        else if(now-last_>100)abort(Reason::gap);
        else if(now-start_>=static_cast<std::uint32_t>(command_.timeout_ms))abort(Reason::deadline);
        else if(!service_.service_mechanisms(now))abort(Reason::mechanism);
        last_=now;
    }
    if(state_!=State::active&&state_!=State::draining)return;
    if(auto c=box_.collect(ticket_)){
        ticket_=0;
        if(c->result==Result::stop_failed){if(reason_==Reason::none)reason_=Reason::stop;if(state_==State::active)mechanism_stop_ack_=service_.stop_mechanisms();state_=State::fault;}
        else if(state_==State::draining){state_=State::fault;}
        else if(c->result!=Result::returned){reason_=Reason::backend;mechanism_stop_ack_=service_.stop_mechanisms();state_=State::fault;}
        else state_=State::complete;
    }
}
bool Supervisor::candidate_arrival(Pose p)const{return state_==State::complete&&reason_==Reason::none&&box_.quiescent()&&within(command_,p);}
}
