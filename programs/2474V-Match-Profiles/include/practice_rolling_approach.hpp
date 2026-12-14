#pragma once
#include "practice_final_approach.hpp"
#include <array>
namespace robot::auton {
// Bounded, single-writer curve/line for supervised unloaded Auto1 only.
// Positions in inches, heading clockwise from +Y. No native motion active.
// Shared practice final line: keep both wheels moving rather than starving the
// inner side during steering. Preserve the existing corridor and capture tests.
inline FinalApproachOutput rollingFinalOutput(Pose actual,Pose target,float maxForward=8.f){
    const auto checked=finalApproachOutput(actual,target,maxForward);
    if(!checked.valid||checked.arrived)return checked;
    constexpr double rad=3.14159265358979323846/180.;
    const double dx=target.x-actual.x,dy=target.y-actual.y,h=target.heading*rad;
    const double forward=dx*std::sin(h)+dy*std::cos(h);
    const double lateral=dx*std::cos(h)-dy*std::sin(h);
    const double heading=std::remainder(double(target.heading-actual.heading),360.);
    if(std::hypot(dx,dy)<=.65)return checked; // bounded turn in place only near capture
    // Stronger cross-track steering until XY capture; then use bounded heading-only correction.
    const double aim=std::clamp(std::atan2(lateral,std::max(std::abs(forward)*.50,1.25))/rad,-22.,22.)*(forward>=0?1.:-1.);
    const double turn=std::clamp(2.0*(heading+aim),-9.,9.);
    constexpr double floor=26.,cap=45.;
    const double linear=std::copysign(std::clamp(6.*std::abs(forward),floor+std::abs(turn),cap-std::abs(turn)),forward);
    return {true,false,int(std::lround(linear+turn)),int(std::lround(linear-turn))};
}
struct RollingApproach {
    std::array<Pose, 65> path{};
    std::array<double, 65> arc{};
    unsigned progress=0;
    bool valid=false, finalLine=false;
    const char* failure="none";
    FinalApproachOutput reject(const char* why){failure=why;return {};}
    static constexpr double rad=3.14159265358979323846/180.;
    static bool finite(Pose p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.heading);}
    static double distance(Pose a,Pose b){return std::hypot(a.x-b.x,a.y-b.y);}
    RollingApproach(Pose start, Pose stage, Pose target){
        if(!finite(start)||!finite(stage)||!finite(target))return;
        const double h=target.heading*rad, a=start.heading*rad;
        const double fx=std::sin(h),fy=std::cos(h);
        const double run=(target.x-stage.x)*fx+(target.y-stage.y)*fy;
        const double side=(target.x-stage.x)*fy-(target.y-stage.y)*fx;
        if(run<4.0||run>8.0||std::abs(side)>.1||std::abs(std::remainder(double(stage.heading-target.heading),360.))>1||distance(start,stage)>20||distance(start,stage)<6)return;
        const Pose p1{float(start.x+2.5*std::sin(a)),float(start.y+2.5*std::cos(a)),0};
        // Pull the curve toward the target right-side normal to compensate for turn lag.
        // This is a provisional unloaded trajectory, not a collision certificate.
        const Pose p2{float(stage.x-5.0*fx+2.5*fy),float(stage.y-5.0*fy-2.5*fx),0};
        for(unsigned i=0;i<=48;++i){
            const double t=i/48.,u=1-t;
            path[i]={float(u*u*u*start.x+3*u*u*t*p1.x+3*u*t*t*p2.x+t*t*t*stage.x),
                     float(u*u*u*start.y+3*u*u*t*p1.y+3*u*t*t*p2.y+t*t*t*stage.y),0};
        }
        for(unsigned i=49;i<path.size();++i){const double t=(i-48)/16.;path[i]={float(stage.x+(target.x-stage.x)*t),float(stage.y+(target.y-stage.y)*t),target.heading};}
        for(unsigned i=1;i<path.size();++i)arc[i]=arc[i-1]+distance(path[i],path[i-1]);
        valid=true;
    }
    FinalApproachOutput output(Pose actual,Pose target,bool liftReady){
        if(!valid||!finite(actual)||!finite(target))return reject("invalid rolling geometry/feedback");
        if(finalLine){auto o=rollingFinalOutput(actual,target);if(!o.valid)return reject("final line capture/corridor");return o;}
        // Search only forward along this short, non-self-intersecting curve.
        unsigned nearest=progress;double d=distance(actual,path[nearest]);
        for(unsigned i=progress+1;i<path.size();++i){const double v=distance(actual,path[i]);if(v<d){d=v;nearest=i;}}
        if(d>2.0)return reject("curve tracking corridor"); // tracking corridor, not a collision certificate
        progress=nearest;
        const double h=target.heading*rad,dx=target.x-actual.x,dy=target.y-actual.y;
        const double forward=dx*std::sin(h)+dy*std::cos(h), lateral=dx*std::cos(h)-dy*std::sin(h);
        const double heading=std::remainder(double(target.heading-actual.heading),360.);
        // Enter final line only after adequate alignment AND lift clearance.
        // No zero output or separate motion start at this transition.
        if(progress>=36&&forward<=7.0&&forward>=3.0&&std::abs(lateral)<=.65&&std::abs(heading)<=10){
            if(!liftReady)return reject("lift not ready at rolling handoff"); // fail closed before contact corridor
            const auto o=rollingFinalOutput(actual,target);
            if(!o.valid)return reject("final line entry corridor");
            finalLine=true;return o;
        }
        if(progress>=48&&forward<3.0)return reject("missed rolling handoff alignment"); // never drive into score if alignment/gate missed
        unsigned look=progress;
        while(look+1<path.size()&&arc[look]-arc[progress]<2.5)++look;
        const auto p=path[look];
        const double desired=std::atan2(p.x-actual.x,p.y-actual.y)/rad;
        const double e=std::remainder(desired-actual.heading,360.);
        if(std::abs(e)>100)return reject("curve lookahead heading"); // no reverse or uncontrolled turn on curve
        const double linear=std::clamp(36.-.42*std::abs(e),14.,36.);
        const double turn=std::clamp(1.5*e,-29.,29.);
        const double l=linear+turn,r=linear-turn;
        const double scale=std::max(1.,std::max(std::abs(l),std::abs(r))/45.);
        return {true,false,int(std::lround(l/scale)),int(std::lround(r/scale))};
    }
};
}
