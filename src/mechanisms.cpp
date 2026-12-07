#include "mechanisms.hpp"
#include "telemetry_queue.hpp"
namespace robot::mechanisms {
namespace c=config;
bool Mechanisms::fail(){fault_=true;if(lift_.status().mode!=LiftMode::fault)lift_.fault(LiftResult::hardware_fault);pulse_active_=false;toggle_result_=ToggleResult::fault;owner_=Mode::disabled;const bool a=hw_.write_lift({});const bool b=hw_.write_toggle(0);(void)a;(void)b;return false;}
bool Mechanisms::initialize_once(Qualification q,std::uint32_t now){
    if(attempted_||fault_||!q.home_confirmed||!q.lift_limits||!q.lift_feedback||!q.claw_polarity||!q.toggle_direction)return false;
    q_=q;return initialize_hardware_once(now);
}
bool Mechanisms::initialize_driver_commissioning_once(bool home_confirmed,std::uint32_t now){
    if(hw_.mode()==Mode::autonomous)return false;
    return initialize_driver_startup_once(home_confirmed,now);
}
bool Mechanisms::initialize_driver_startup_once(bool home_confirmed,std::uint32_t now){
    if(!home_confirmed||attempted_||fault_)return false;
    commissioning_only_=true; q_={}; // Never claim physical qualifications from startup homing.
    return initialize_hardware_once(now);
}
bool Mechanisms::initialize_hardware_once(std::uint32_t now){
    attempted_=true;
    // One startup call, under the owner lock; no re-zero on session changes.
    const bool a=hw_.write_lift({});const bool b=hw_.write_toggle(0);
    if(!a||!b||!hw_.prepare_lift()||!hw_.reset_lift_position()||!lift_.establish_home(hw_.lift_position(),now))return fail();
    if(!hw_.write_claw(false))return fail();
    claw_known_=true;claw_open_=false;initialized_=true;last_=now;return true;
}
bool Mechanisms::begin(Mode mode,std::uint32_t now){
    if(!initialized_||fault_||owner_!=Mode::disabled||mode==Mode::disabled||(commissioning_only_&&mode!=Mode::driver&&!auton_enabled_)||hw_.mode()!=mode)return false;
    if(mode==Mode::autonomous&&!hw_.healthy())return fail();
    const bool a=hw_.write_lift({}),b=hw_.write_toggle(0);
    if(!a||!b){
        // The caller quarantines and verifies zeros before a new driver session.
        // A failed zero write is not proof that the P16 reference was lost.
        if(mode==Mode::driver)return false;
        return fail();
    }
    owner_=mode;last_=now;lift_rearm_=false;toggle_rearm_=false;return true;
}
bool Mechanisms::authorized(Mode mode){
    if(!initialized_||fault_||owner_!=mode||mode==Mode::disabled)return false;
    if(hw_.mode()!=mode){stop();return false;}
    if(mode==Mode::autonomous&&!hw_.healthy())return fail();
    return true;
}
bool Mechanisms::output(LiftOutput out){
    if(out.value!=0&&(owner_==Mode::disabled||hw_.mode()!=owner_)){stop();return false;}
    if(!hw_.write_lift(out))return fail();
    if(lift_.status().mode==LiftMode::fault)return fail();
    return true;
}
bool Mechanisms::toggle(int command){
    if(command&&(owner_==Mode::disabled||hw_.mode()!=owner_)){stop();return false;}
    if(!hw_.write_toggle(command))return fail();
    return true;
}
bool Mechanisms::claw(bool open){
    if(!claw_known_||owner_==Mode::disabled)return false;
    if(hw_.mode()!=owner_){stop();return false;}
    if(!hw_.write_claw(open)){claw_known_=false;return fail();}
    claw_open_=open;return true;
}
bool Mechanisms::driver_tick(DriverInput in,std::uint32_t now){
    if(!authorized(Mode::driver))return false;
    if(now-last_>c::update_gap_ms){
        // A missed update stops both outputs; require fresh neutral input, not a reboot.
        lift_.stop(); lift_rearm_=true; toggle_rearm_=true; last_=now;
        const bool l=hw_.write_lift({}),t=hw_.write_toggle(0);return l&&t;
    }
    last_=now;
    const double p=hw_.lift_position();
    if(lift_rearm_){
        if(!hw_.write_lift({}))return false;
        if(!in.l1&&!in.l2&&!in.down_edge&&hw_.healthy())lift_rearm_=false;
    }else if(lift_.ready()){
        if(in.down_edge&&!in.l1&&!in.l2){
            if(lift_.status().mode==LiftMode::manual)lift_.stop();
            preset_accepted_=lift_.target(c::intake_deg,c::driver_preset_timeout_ms,Finish::hold,(commissioning_only_||c::driver_preset_hold_validated),p,now);
        }else if(in.down_edge)preset_accepted_=false;
        const auto command=lift_.manual(in.l1,in.l2,p,now);
        if(!hw_.write_lift(command)){
            lift_.stop();lift_rearm_=true;preset_accepted_=false;
            telemetry::printf("DRIVER LIFT STOP: command rejected; release and fresh healthy reading required\n");
            if(!hw_.write_lift({}))return false;
        }
    }else if(!hw_.write_lift({}))return false; // invalid P16 remains a local latched fault
    if(in.r1_edge&&claw_known_){
        if(hw_.write_claw(!claw_open_))claw_open_=!claw_open_;
        else {claw_known_=false;telemetry::printf("DRIVER CLAW STOP: write failed\n");}
    }
    const int automatic=(in.automatic_toggle==127||in.automatic_toggle==-127)?in.automatic_toggle:0;
    const int command=in.b||in.x?(in.b==in.x?0:(in.b?c::toggle_power:-c::toggle_power)):automatic;
    if(toggle_rearm_){
        if(!hw_.write_toggle(0))return false;
        if(!in.b&&!in.x&&!automatic)toggle_rearm_=false;
    }else if(!hw_.write_toggle(command)){
        toggle_rearm_=true;toggle_result_=ToggleResult::fault;
        telemetry::printf("DRIVER TOGGLE STOP: command rejected; release to rearm\n");
        if(!hw_.write_toggle(0))return false;
    }
    return true;
}
bool Mechanisms::auton_target(double d,std::uint32_t timeout,Finish finish,std::uint32_t now){
    if(!authorized(Mode::autonomous)||pulse_active_||lift_.status().mode!=LiftMode::idle)return false;
    if(now-last_>c::update_gap_ms){stop();return false;}
    const bool accepted=lift_.target(d,timeout,finish,c::auton_hold_validated,hw_.lift_position(),now);
    if(lift_.status().mode==LiftMode::fault)return fail();
    return accepted;
}
bool Mechanisms::auton_target_height(double inches,geometry::HeightReference reference,std::uint32_t timeout,Finish finish,std::uint32_t now){
    const auto d=geometry::liftDegrees(inches,reference);
    if(!d||*d>geometry::height_command_ceiling_deg)return false;
    return auton_target(*d,timeout,finish,now); // same authority, overlap, health and degree-based policy
}
bool Mechanisms::pinnacle_claw(bool open){
    if(!initialized_||fault_||owner_!=Mode::disabled||hw_.mode()!=Mode::autonomous||!claw_known_)return false;
    if(!hw_.write_claw(open)){claw_known_=false;return fail();}
    claw_open_=open;return true;
}
bool Mechanisms::auton_claw(bool open){
    return authorized(Mode::autonomous)&&(!pulse_active_||c::claw_toggle_overlap_validated)&&claw(open);
}
bool Mechanisms::auton_toggle(std::uint32_t duration,std::uint32_t now){
    if(!authorized(Mode::autonomous)||pulse_active_||!duration||duration>=0x80000000u||lift_.status().mode!=LiftMode::idle)return false;
    if(now-last_>c::update_gap_ms){stop();return false;}
    if(!toggle(c::toggle_power))return false;
    pulse_active_=true;pulse_start_=now;pulse_duration_=duration;toggle_result_=ToggleResult::running;last_=now;return true;
}
bool Mechanisms::auton_tick(std::uint32_t now){
    if(!authorized(Mode::autonomous))return false;
    if(now-last_>(pulse_active_?c::toggle_service_ms:c::update_gap_ms)){stop();return false;}last_=now;
    if(pulse_active_&&now-pulse_start_>=pulse_duration_){if(!toggle(0))return false;pulse_active_=false;toggle_result_=ToggleResult::reached;}
    if(!output(lift_.update(hw_.lift_position(),now)))return false;
    const auto result=lift_.status().result;
    return result!=LiftResult::timeout &&
       result!=LiftResult::update_gap &&
       result!=LiftResult::limit;}
bool Mechanisms::stop_lift(){if(!initialized_)return false;lift_.stop();if(!hw_.write_lift({}))return fail();return !fault_;}
bool Mechanisms::stop(){
    if(!attempted_)return false;
    owner_=Mode::disabled;lift_.stop();if(pulse_active_)toggle_result_=ToggleResult::cancelled;pulse_active_=false;
    const bool a=hw_.write_lift({}),b=hw_.write_toggle(0);
    if(!a||!b)return fail();
    return !fault_;
}
Status Mechanisms::status() const{return {lift_.status(),toggle_result_,claw_known_,claw_open_,fault_,preset_accepted_};}
}
