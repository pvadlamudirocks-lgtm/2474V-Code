#include "native_output_guard.hpp"
#include <algorithm>
#include <cmath>

namespace robot::navigation {
namespace { std::atomic<NativeOutputGuard*> bound{nullptr}; }
NativeOutputGuard::NativeOutputGuard(Command c,const std::atomic<bool>& cancelled,
                                     OutputEnvironment& env,std::uint32_t submitted)
    :command_(c),cancelled_(cancelled),env_(env),submitted_(submitted){}
void NativeOutputGuard::reject(OutputFault why){if(fault_==OutputFault::none)fault_=why;}
bool NativeOutputGuard::allowed(bool check_health){
    if(fault_!=OutputFault::none||finished_)return false;
    if(!env_.owns_output()){reject(OutputFault::owner);return false;}
    if(cancelled_.load(std::memory_order_acquire)){reject(OutputFault::cancelled);return false;}
    if(!env_.autonomous_enabled()){reject(OutputFault::mode);return false;}
    if(env_.now_ms()-submitted_>=static_cast<std::uint32_t>(command_.timeout_ms)){
        reject(OutputFault::deadline);return false;
    }
    if(check_health){
        if(!env_.healthy()){reject(OutputFault::health);return false;}
        // Reads may block. Recheck cancellation/mode/deadline/owner afterwards.
        return allowed(false);
    }
    return true;
}
bool NativeOutputGuard::enter(Kind kind,float max_speed,int timeout,bool async){
    if(entered_||finished_||!valid(command_)||async||kind!=command_.kind||
       !std::isfinite(max_speed)||max_speed!=command_.max_speed||timeout!=command_.timeout_ms){
        reject(OutputFault::entry);return false;
    }
    // Swing HOLD torque and brake-mode restore require their own qualification.
    if(kind==Kind::swing){reject(OutputFault::unsupported);return false;}
    if(!allowed(true))return false;
    entered_=true;return true;
}
bool NativeOutputGuard::check(){return entered_&&allowed(true);}
bool NativeOutputGuard::numbers(std::initializer_list<double> vals){
    for(double v:vals)if(!std::isfinite(v)){reject(OutputFault::numeric);return false;}
    return fault_==OutputFault::none&&!finished_;
}
bool NativeOutputGuard::stop_pair(){
    if(!env_.owns_output()){reject(OutputFault::owner);return false;}
    const bool l=env_.zero(Side::left);
    // Lease must remain stable during shutdown; if lost, do not write as a stale owner.
    const bool r=env_.owns_output()&&env_.zero(Side::right);
    if(!l||!r){reject(OutputFault::stop);return false;}
    return true;
}
bool NativeOutputGuard::pair(double left,double right){
    if(!check()||!numbers({left,right})){if(entered_&&!finished_)stop_pair();return false;}
    // Preserve relative left/right ratio. Validate before any integer cast.
    const double cap=command_.max_speed;
    const double peak=std::max(std::fabs(left),std::fabs(right));
    if(peak>cap){left=(left/peak)*cap;right=(right/peak)*cap;}
    if(!numbers({left,right})){stop_pair();return false;}
    const int l=static_cast<int>(std::clamp(left,-cap,cap));
    const int r=static_cast<int>(std::clamp(right,-cap,cap));
    if(!allowed(false)){stop_pair();return false;}
    if(!env_.move(Side::left,l)){reject(OutputFault::write);stop_pair();return false;}
    // Never send a second powered command after a detected cancellation/fault.
    if(!allowed(true)){stop_pair();return false;}
    if(!env_.move(Side::right,r)){reject(OutputFault::write);stop_pair();return false;}
    if(!allowed(false)){stop_pair();return false;}
    return true;
}
bool NativeOutputGuard::finish(){
    if(finished_)return complete_clean();
    // A native return without a permitted entry is never successful.
    if(!entered_)reject(OutputFault::entry);
    else if(fault_==OutputFault::none)allowed(false);
    stop_confirmed_=stop_pair();finished_=true;
    return complete_clean();
}
bool bind_native_output(NativeOutputGuard& guard){
    if(!guard.owner_current())return false;
    NativeOutputGuard* expected=nullptr;
    return bound.compare_exchange_strong(expected,&guard,std::memory_order_acq_rel);
}
bool unbind_native_output(NativeOutputGuard& guard){
    if(!guard.owner_current())return false;
    NativeOutputGuard* expected=&guard;
    return bound.compare_exchange_strong(expected,nullptr,std::memory_order_acq_rel);
}
NativeOutputGuard* active_native_output(){
    auto* guard=bound.load(std::memory_order_acquire);
    return guard&&guard->owner_current()?guard:nullptr;
}
}
