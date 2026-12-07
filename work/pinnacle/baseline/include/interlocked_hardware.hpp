#pragma once
#include "runtime_interlock.hpp"
#include "driver_control.hpp"
#include "mechanisms.hpp"
namespace robot::integration {
// Lock all writes, including startup configuration and final zero. Output
// calls that cannot obtain the lock within the short bounded retry fail closed.
class OutputWait {
public: virtual ~OutputWait()=default;virtual void pause()=0;
};
class WriteLease final {
public:
    WriteLease(OutputInterlock& g,OutputWait& w):g_(g){for(int i=0;i<5;++i){if(g_.try_lock()){held_=true;break;}if(i!=4)w.pause();}}
    ~WriteLease(){if(held_)g_.unlock();}
    WriteLease(const WriteLease&)=delete;WriteLease& operator=(const WriteLease&)=delete;
    explicit operator bool()const{return held_;}
private:OutputInterlock& g_;bool held_=false;
};
class InterlockedDrive final:public driver::Hardware {
public:
    InterlockedDrive(driver::Hardware& raw,OutputInterlock& gate,OutputWait& wait):raw_(raw),gate_(gate),wait_(wait){}
    driver::Mode mode()override{return raw_.mode();}
    std::optional<driver::Input> read_input()override{return raw_.read_input();}
    driver::Feedback read_feedback()override{return raw_.read_feedback();}
    bool set_brake(driver::Brake b)override {WriteLease l(gate_,wait_);if(!l)return false;if(b==driver::Brake::coast&&!gate_.permitted())return false;const bool ok=raw_.set_brake(b);if(!ok)gate_.trip(OutputInterlock::Fault::write);return ok;}
    bool write_mv(driver::Pair v)override {WriteLease l(gate_,wait_);if(!l)return false;if((v.left||v.right)&&!gate_.permitted())return false;const bool ok=raw_.write_mv(v);if(!ok)gate_.trip(OutputInterlock::Fault::write);return ok;}
private:driver::Hardware& raw_;OutputInterlock& gate_;OutputWait& wait_;
};
class InterlockedMechanisms final:public mechanisms::Hardware {
public:
    InterlockedMechanisms(mechanisms::Hardware& raw,OutputInterlock& gate,OutputWait& wait):raw_(raw),gate_(gate),wait_(wait){}
    mechanisms::Mode mode()override{return raw_.mode();}
    bool healthy()override{return raw_.healthy();}
    double lift_position()override{return raw_.lift_position();}
    bool prepare_lift()override{return write(true,[&]{return raw_.prepare_lift();});}
    bool reset_lift_position()override{return write(true,[&]{return raw_.reset_lift_position();});}
    bool write_lift(mechanisms::LiftOutput o)override{return write(o.value!=0,[&]{return raw_.write_lift(o);});}
    bool write_toggle(int c)override{return write(c!=0,[&]{return raw_.write_toggle(c);});}
    bool write_claw(bool open)override{return write(true,[&]{return raw_.write_claw(open);});}
private:
    template<class F> bool write(bool powered,F f){WriteLease l(gate_,wait_);if(!l|| (powered&&!gate_.permitted()))return false;const bool ok=f();if(!ok)gate_.trip(OutputInterlock::Fault::write);return ok;}
    mechanisms::Hardware& raw_;OutputInterlock& gate_;OutputWait& wait_;
};
// Independent watchdog owner may ONLY zero motors under this same output lock.
// Do not change pneumatic state (could drop preload) or tare sensor.
inline bool emergency_zero(OutputInterlock& gate,driver::Hardware& drive,mechanisms::Hardware& mech){
    if(!gate.armed()||gate.fault()==OutputInterlock::Fault::none)return false;
    OutputLock l(gate);if(!l)return false;
    const bool d=drive.write_mv({0,0});const bool lift=mech.write_lift({});const bool toggle=mech.write_toggle(0);
    return d&&lift&&toggle;
}
}
