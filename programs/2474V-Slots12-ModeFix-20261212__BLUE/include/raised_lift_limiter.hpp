#pragma once
#include "commissioning_drive_policy.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace robot::commissioning {
// Initial driver-only commissioning envelope, NOT a validated anti-tip threshold.
// No hardware writes, no autonomous authority, no autonomous recovery.
class RaisedLiftLimiter {
public:
    int cap_mv=12000, turn_cap_mv=12000;
    bool restricted=false;
    void reset(){*this=RaisedLiftLimiter{};}
    DriveOutput apply(DriveInput in, DriveOutput request, double position,
                      bool session, bool raising, std::uint32_t now) {
        if(!in.valid || !in.allowed || in.held || !request.active ||
           in.forward< -127 || in.forward>127 || in.turn< -127 || in.turn>127) {reset();return {};}
        const bool neutral=std::abs(in.forward)<=5&&std::abs(in.turn)<=5;
        const bool known=session&&std::isfinite(position)&&position>=-100.0&&position<=3000.0;
        // Engage early on L1, before the next mechanism tick raises the lift.
        const double height=known?std::max(position,raising?400.0:0.0):3000.0;
        if(neutral) elevated_latched_=false;
        if(known&&height>100.0) elevated_latched_=true;
        const double effective_height=elevated_latched_?std::max(height,400.0):height;
        restricted=!known||effective_height>100.0;
        cap_mv=!known?0:effective_height<=100.0?12000:effective_height<1000.0?3000:2400;
        turn_cap_mv=!known?0:effective_height<=100.0?12000:effective_height<1000.0?1200:800;
        const auto gap=now-last_ms_;
        const auto dt=(!primed_||gap>50)?10u:std::min<decltype(gap)>(gap,20u);
        if(!primed_||gap>50){left_=right_=0;}
        last_ms_=now;primed_=true;
        // Keep legacy neutral brake behavior; never sustain propulsion on release.
        if(neutral){left_=right_=0;return request;}
        if(!known){left_=right_=0;return {0,0,true};}
        if(!restricted){left_=request.left;right_=request.right;return request;}
        const double f=(request.left+request.right)/2.0;
        const double t=std::clamp((request.left-request.right)/2.0,-double(turn_cap_mv),double(turn_cap_mv));
        double l=f+t,r=f-t;
        const double peak=std::max(std::abs(l),std::abs(r));
        if(peak>cap_mv){l*=cap_mv/peak;r*=cap_mv/peak;}
        // Slow increasing magnitude, allow immediate reduction. A reversal must
        // pass through zero. No persistent command in the old direction.
        const double step=6.0*dt; // mV/ms, provisional 6000 mV/s
        left_=advance(left_,l,step);right_=advance(right_,r,step);
        // A changing height cap must never be exceeded by stored state.
        left_=std::clamp(left_,-double(cap_mv),double(cap_mv));
        right_=std::clamp(right_,-double(cap_mv),double(cap_mv));
        // Enforce final differential cap even after independent channel ramping.
        const double diff=(left_-right_)/2.0;
        if(std::abs(diff)>turn_cap_mv){const double scale=turn_cap_mv/std::abs(diff);left_*=scale;right_*=scale;}
        return {int(left_),int(right_),true};
    }
private:
    static double advance(double previous,double target,double step){
        if(target==0||previous*target<0)return 0;
        const double magnitude=std::min(std::abs(target),std::abs(previous)+step);
        return std::copysign(magnitude,target);
    }
    double left_=0,right_=0;
    bool primed_=false,elevated_latched_=false;
    std::uint32_t last_ms_=0;
};
}
