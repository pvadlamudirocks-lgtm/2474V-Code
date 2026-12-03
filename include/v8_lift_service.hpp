#pragma once
#include "lift_control.hpp"
#include <algorithm>
#include <cmath>

namespace robot::auton {
// The combined V8 reduced-voltage PI, isolated from I/O for regression tests.
// Original rollback runner remains byte-for-byte unchanged.
class V8LiftService {
    mechanisms::LiftControl control_{4.0};
    double integral_=0,previous_error_=0;
    unsigned previous_update_=0;
    bool soft_home_=false;
public:
    explicit V8LiftService(bool soft_home=false):soft_home_(soft_home){}
    bool begin(double p,unsigned now){
        return control_.establish_home(p,now)&&target(0,4000,p,now);
    }
    bool target(double d,unsigned timeout,double p,unsigned now){
        if(!std::isfinite(d)||d<0||d>400)return false;
        if(!control_.target(d,timeout,mechanisms::Finish::hold,true,p,now))return false;
        integral_=0;previous_error_=0;previous_update_=now;return true;
    }
    bool update(double p,unsigned now,int& mv){
        mv=0;
        if(!std::isfinite(p)||p < -mechanisms::config::tolerance_deg||p>400)return false;
        const auto out=control_.update(p,now);const auto st=control_.status();
        if((st.result!=mechanisms::LiftResult::running&&st.result!=mechanisms::LiftResult::reached)||out.velocity)return false;
        const double error=st.target-p;
        const double dt=std::min<unsigned long>(now-previous_update_,50UL)*.001;
        previous_update_=now;
        if(std::abs(error)<=4.0||error*previous_error_<0)integral_=0;
        if(std::abs(error)>4.0){
            const double proposed=std::clamp(integral_+500.0*error*dt,-3500.0,3500.0);
            const double command=out.value+proposed;
            if(std::abs(command)<=6000||command*error<0)integral_=proposed;
        }
        previous_error_=error;
        mv=static_cast<int>(std::clamp(out.value+integral_,-6000.0,6000.0));
        // Opt-in only. Slow earlier and taper downward command as home approaches.
        // Never relax the existing -2 degree / 400 degree envelope or stop floor.
        if(soft_home_&&st.target==0&&p<=65&&mv<0){
            const double cap=std::clamp(600.0+(p-12.0)*25.0,600.0,1500.0);
            mv=std::max(mv,-static_cast<int>(cap));
            integral_=0;
        }
        if(st.target==0&&p<=40&&mv<0){
            mv=std::max(mv,-1500);
            if(p<=mechanisms::config::lower_stop_deg){mv=0;integral_=0;}
        }
        return true;
    }
    mechanisms::LiftStatus status()const{return control_.status();}
};
}
