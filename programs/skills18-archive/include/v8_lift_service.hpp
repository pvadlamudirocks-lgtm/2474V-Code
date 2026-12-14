#pragma once
#include "lift_control.hpp"
#include <algorithm>
#include <cmath>

namespace robot::auton {
// The combined V8 reduced-voltage PI, isolated from I/O for regression tests.
// Original rollback runner remains byte-for-byte unchanged.
class V8LiftService {
    mechanisms::LiftControl control_;
    double integral_=0,previous_error_=0;
    unsigned previous_update_=0;
    bool soft_home_=false;
    bool practice_recovery_=false, recovering_=false, extended_range_=false, fast_practice_=false;
    unsigned recovery_started_=0;
    bool skills_negative_=false;
    double lowerStop()const{return skills_negative_?skills18::lower_stop:mechanisms::config::lower_stop_deg;}
public:
    static constexpr int practice_raise_cap=9000;
    static constexpr unsigned home_recovery_ms=350;
    static constexpr double extended_target_ceiling=510.0, extended_feedback_ceiling=540.0;
    explicit V8LiftService(bool soft_home=false,bool practice_recovery=false,bool extended_range=false,bool fast_practice=false,bool skills_negative=false)
      :control_(4.0,practice_recovery,skills_negative),soft_home_(soft_home||practice_recovery),practice_recovery_(practice_recovery),extended_range_(practice_recovery&&extended_range),fast_practice_(practice_recovery&&fast_practice),skills_negative_(skills_negative){}
    double targetCeiling()const{return extended_range_?extended_target_ceiling:400.0;}
    double feedbackCeiling()const{return extended_range_?extended_feedback_ceiling:400.0;}
    double lowerFeedbackFloor()const{return skills_negative_?skills18::feedback_floor:practice_recovery_?mechanisms::LiftControl::practice_home_feedback_floor:-mechanisms::config::tolerance_deg;}
    double settleTolerance(double target)const{
        return mechanisms::lift_tolerances::settling(target,practice_recovery_).tolerance;
    }
    bool settleAccepted(double target,double position)const{
        return mechanisms::lift_tolerances::settling(target,practice_recovery_).accepts(target,position);
    }
    int raiseCap()const{return fast_practice_?10500:practice_recovery_?practice_raise_cap:6000;}
    int highRaiseCap()const{return fast_practice_?4000:3000;}
    int lowerCap()const{return fast_practice_?7000:6000;}
    bool recovering()const{return recovering_;}
    bool begin(double p,unsigned now){
        return control_.establish_home(p,now)&&target(0,4000,p,now);
    }
    bool target(double d,unsigned timeout,double p,unsigned now){
        if(!std::isfinite(d)||d<(skills_negative_?skills18::min_target:0.)||d>targetCeiling()||!std::isfinite(p)||p>feedbackCeiling())return false;
        if(!control_.target(d,timeout,mechanisms::Finish::hold,true,p,now))return false;
        integral_=0;previous_error_=0;previous_update_=now;recovering_=false;return true;
    }
    bool update(double p,unsigned now,int& mv){
        mv=0;
        if(!std::isfinite(p)||p>feedbackCeiling())return false;
        if(skills_negative_&&p<skills18::feedback_floor)return false;
        const bool below_home=p < -mechanisms::config::tolerance_deg && (!skills_negative_||control_.status().target==0);
        if(below_home&&(!practice_recovery_||control_.status().target!=0||p<mechanisms::LiftControl::practice_home_feedback_floor))return false;
        if(below_home){
            if(!recovering_){recovering_=true;recovery_started_=now;integral_=0;}
            if(now-recovery_started_>=home_recovery_ms)return false;
        }else if(recovering_){recovering_=false;integral_=0;}
        const auto out=control_.update(p,now);const auto st=control_.status();
        if((st.result!=mechanisms::LiftResult::running&&st.result!=mechanisms::LiftResult::reached)||out.velocity)return false;
        const double error=st.target-p;
        /* V4 T54 LIFT STABILIZATION */
        const int active_raise_cap=extended_range_&&st.target>400
            ?highRaiseCap()
            :(fast_practice_&&st.target>0?6000:raiseCap());
        // Faster descent only away from home; retain the normal cap near home.
        const int active_lower_cap=st.target==0&&p<=100
            ?6000
            :(fast_practice_&&st.target>0?4000:lowerCap());
        const double dt=std::min<unsigned long>(now-previous_update_,50UL)*.001;
        previous_update_=now;
        if(std::abs(error)<=4.0||error*previous_error_<0)integral_=0;
        if(std::abs(error)>4.0){
            const double proposed=std::clamp(integral_+(fast_practice_&&st.target>0?250.0:500.0)*error*dt,-3500.0,3500.0);
            const double command=out.value+proposed;
            if((command>=-active_lower_cap&&command<=active_raise_cap)||command*error<0)integral_=proposed;
        }
        previous_error_=error;
        mv=static_cast<int>(std::clamp(out.value+integral_,-double(active_lower_cap),double(active_raise_cap)));
        // Opt-in only. Slow earlier and taper downward command as home approaches.
        // The downward stop remains active; the practice feedback recovery is inward-only.
        if(soft_home_&&st.target==0&&p<=65&&mv<0){
            const double cap=std::clamp(600.0+(p-12.0)*25.0,600.0,1500.0);
            mv=std::max(mv,-static_cast<int>(cap));
            integral_=0;
        }
        // Home practice only: overcome near-home low-output stall.
        if(fast_practice_&&st.target==0&&p>settleTolerance(0)&&p<=25.0&&mv<0){
            mv=std::min(mv,-1000);
        }
        if(skills_negative_&&st.target<0&&p<=st.target+35.0&&mv<0){
            mv=std::max(mv,-1200);integral_=0;
        }
        if(st.target==0&&p<=40&&mv<0){
            mv=std::max(mv,-1500);
            if(p<=mechanisms::config::lower_stop_deg){mv=0;integral_=0;}
        }
        if(practice_recovery_){
            // Never command farther below the lower stop or above the bounded
            // practice ceiling, including residual integral. Recovery is inward only.
            if(p<=lowerStop()&&mv<0){mv=0;integral_=0;}
            if(p>=feedbackCeiling()&&mv>0){mv=0;integral_=0;}
            // V4 T42 HOME SUPPORT: fast home practice only.
            // Retain accepted feedback, travel and timeout checks.
            if(fast_practice_&&st.target==0&&
               st.mode==mechanisms::LiftMode::holding&&
               !below_home&&p<=settleTolerance(0)){
                integral_=0;
                mv=std::max(mv,0);
                if(p<=1.25)mv=std::max(mv,1000);
            }

            if(below_home){
                mv=fast_practice_?900:std::clamp(mv,600,900);
            } // bounded positive-only correction
        }
        return true;
    }
    mechanisms::LiftStatus status()const{return control_.status();}
};
}
