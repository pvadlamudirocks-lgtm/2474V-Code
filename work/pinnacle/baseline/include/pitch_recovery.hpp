#pragma once
#include "commissioning_drive_policy.hpp"
#include "anti_tip_monitor.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace robot::commissioning {
// Shared bounded pulse calculation. A separate live authorization gate is mandatory.
class PitchRecovery {
public:
    static constexpr bool active_enabled=false;
    static constexpr double level_pitch=0.85, kp=180.0, kd=20.0;
    static constexpr int max_mv=1500;
    static constexpr std::uint32_t max_pulse_ms=150;
    enum class State { normal, correcting, completed };
    struct Decision { DriveOutput output; State state; int proposed_mv; bool owns; };
    void reset(){*this=PitchRecovery{};}
    Decision apply(DriveInput in,DriveOutput request,AntiTipMonitor::Sample s,std::uint32_t now){
        if(!in.valid||!in.allowed||in.held||!request.active){reset();return {{},state_,0,false};}
        const double p=s.pitch-level_pitch;
        const bool valid=s.valid&&s.rate_valid&&now-s.ms<=75u&&std::isfinite(p)&&std::isfinite(s.roll)&&std::isfinite(s.pitch_rate)&&std::isfinite(s.roll_rate)&&std::abs(p)<25.0&&std::abs(s.roll)<10.0&&std::abs(s.pitch_rate)<180.0;
        if(state_==State::normal&&valid&&std::abs(p)>=5.0&&p*s.pitch_rate>0&&(std::abs(p)>=8.0||std::abs(p+0.12*s.pitch_rate)>=9.0)){
            sign_=p>0?1:-1;start_=now;state_=State::correcting;
        }
        if(state_==State::correcting){
            const double command=sign_*(kp*p+kd*s.pitch_rate);
            if(!valid||now-start_>=max_pulse_ms||sign_*p<=3.0||command<=0){state_=State::completed;}
            else {
                const int v=sign_*static_cast<int>(std::lround(std::clamp(command,0.0,double(max_mv))));
                return {{v,v,true},state_,v,true};
            }
        }
        return {request,state_,0,false};
    }
private:
    State state_=State::normal;int sign_=0;std::uint32_t start_=0;
};
// The real IMU must stay level and fresh. Y must be released at neutral,
// then held at neutral, then LY intentionally moved. A/release/error aborts.
// One shot per arm; no automatic restart when holding the input.
class BenchRecovery {
public:
    using Decision=PitchRecovery::Decision;
    enum class Step { locked, released, armed, pulse, spent };
    void reset(){*this=BenchRecovery{};}
    Step step() const{return step_;}
    int direction()const{return direction_;}
    Decision apply(DriveInput in,bool y,bool mechanisms_neutral,AntiTipMonitor::Sample real,std::uint32_t now){
        const bool level=real.valid&&real.rate_valid&&now-real.ms<=75u&&std::isfinite(real.pitch)&&std::isfinite(real.roll)&&std::isfinite(real.pitch_rate)&&std::isfinite(real.roll_rate)&&std::abs(real.pitch-PitchRecovery::level_pitch)<=3.0&&std::abs(real.roll)<=3.0&&std::abs(real.pitch_rate)<=10.0&&std::abs(real.roll_rate)<=10.0;
        const bool valid=in.valid&&in.allowed&&!in.held&&mechanisms_neutral&&level&&std::abs(in.turn)<=5&&std::abs(in.forward)<=127;
        if(!valid){reset();return {{},PitchRecovery::State::normal,0,false};}
        const bool neutral=std::abs(in.forward)<=5;
        if(!y){reset();if(neutral)step_=Step::released;return {{0,0,true},PitchRecovery::State::normal,0,false};}
        if(step_==Step::released){step_=neutral?Step::armed:Step::spent;}
        if(step_==Step::armed&& !neutral){
            if(std::abs(in.forward)<40)return {{0,0,true},PitchRecovery::State::normal,0,false};
            direction_=in.forward>0?1:-1;start_=now;step_=Step::pulse;controller_.reset();
        }
        if(step_==Step::pulse){
            const auto elapsed=now-start_;
            if(neutral||direction_*in.forward<40||elapsed>=150u){step_=Step::spent;return {{0,0,true},PitchRecovery::State::completed,0,false};}
            // Synthetic trajectory: developing tip, recovering, then level.
            const double p=elapsed<50u?6.0:elapsed<100u?4.0:2.0;
            const double rate=elapsed<50u?30.0:0.0;
            AntiTipMonitor::Sample synthetic{true,true,PitchRecovery::level_pitch+direction_*p,0.0,direction_*rate,0.0,now};
            auto d=controller_.apply(in,{0,0,true},synthetic,now);
            if(!d.owns)step_=Step::spent;
            return d;
        }
        return {{0,0,true},PitchRecovery::State::normal,0,false};
    }
private:
    Step step_=Step::locked;int direction_=0;std::uint32_t start_=0;PitchRecovery controller_;
};
// Integrated driver commissioning: opt-in one shot per Y hold. No lift caps.
// Only after intentional straight driving and release of the stick; the driver
// may take back control immediately. No live correction during commanded turns.
class LiveRecovery {
public:
    static constexpr bool active_enabled=false; // Phase 6A: retired live actuation
    enum class Arm { locked, released, armed, spent };
    using Decision=PitchRecovery::Decision;
    Arm arm() const {return arm_;}
    void reset(){*this=LiveRecovery{};}
    Decision apply(DriveInput in,DriveOutput request,bool y,bool mech_neutral,
                   AntiTipMonitor::Sample s,std::uint32_t now){
        using State=PitchRecovery::State;
        const auto pass=[&](){return Decision{request,State::normal,0,false};};
        const bool input_ok=in.valid&&in.allowed&&!in.held&&request.active&&std::abs(in.forward)<=127&&std::abs(in.turn)<=127;
        if(!input_ok){reset();return {{},State::normal,0,false};}
        if constexpr (!active_enabled) { reset(); return pass(); }
        const bool neutral=std::abs(in.forward)<=5&&std::abs(in.turn)<=5;
        const bool sample_ok=s.valid&&s.rate_valid&&now-s.ms<=75u&&std::isfinite(s.pitch)&&std::isfinite(s.roll)&&std::isfinite(s.pitch_rate)&&std::isfinite(s.roll_rate)&&std::abs(s.pitch-PitchRecovery::level_pitch)<25.0&&std::abs(s.roll)<10.0&&std::abs(s.pitch_rate)<180.0;
        const bool level=sample_ok&&std::abs(s.pitch-PitchRecovery::level_pitch)<=2.0&&std::abs(s.roll)<=2.0&&std::abs(s.pitch_rate)<=5.0&&std::abs(s.roll_rate)<=5.0;
        if(!y){reset();if(neutral&&level&&mech_neutral)arm_=Arm::released;return pass();}
        if(!sample_ok||!mech_neutral||std::abs(in.turn)>5){arm_=Arm::spent;core_.reset();return pass();}
        if(arm_==Arm::released)arm_=(neutral&&level)?Arm::armed:Arm::spent;
        if(arm_!=Arm::armed)return pass();
        if(!neutral){
            if(pulsing_){arm_=Arm::spent;core_.reset();return pass();}
            if(std::abs(in.forward)>=15){recent_drive_=true;last_drive_=now;}
            return pass();
        }
        if(!recent_drive_||now-last_drive_>500u){
            if(pulsing_){arm_=Arm::spent;core_.reset();}
            recent_drive_=false;return pass();
        }
        auto d=core_.apply(in,request,s,now);
        if(d.owns){pulsing_=true;return d;}
        if(pulsing_||d.state==State::completed){arm_=Arm::spent;pulsing_=false;}
        return d;
    }
private:
    Arm arm_=Arm::locked;PitchRecovery core_{};
    bool recent_drive_=false,pulsing_=false;std::uint32_t last_drive_=0;
};

}
