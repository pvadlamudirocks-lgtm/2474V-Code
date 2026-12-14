#pragma once
#include <cmath>

namespace robot::mechanisms::lift_tolerances {
// Existing P16-degree policies, centralized without new physical qualification.
// A settling envelope is NOT a certificate of collision-free loaded clearance.
inline constexpr double scoring_deg=4.0, home_deg=10.0;
struct Envelope {
    double tolerance;
    bool floor_enabled=false;
    double floor=0;
    bool accepts(double target,double position)const {
        return std::isfinite(target)&&std::isfinite(position)&&
            std::abs(target-position)<=tolerance&&(!floor_enabled||position>=floor);
    }
};
inline Envelope settling(double target,bool practice,double ordinary=scoring_deg){
    if(practice&&std::abs(target-119.79)<0.001)return {12.0,true,115.0};
    if(practice&&std::abs(target-288.72)<0.001)return {20.0,true,268.72};
    return {practice&&target==0?home_deg:ordinary};
}
// Contact scoring never inherits a broad transit/clearance settling envelope.
inline bool scoring(double target,double position){return Envelope{scoring_deg}.accepts(target,position);}
}
