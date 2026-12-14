#pragma once
#include "practice_rolling_approach.hpp"
namespace robot::auton {
// Provisional swept path; measured anchors are inputs, not retuned here.
// Reuses the existing bounded rolling controller. No new PID or motor writer.
struct FastPreloadPath : RollingApproach {
    Pose origin,wall;
    bool wallComplete=false;
    FastPreloadPath(Pose start,Pose exit,Pose stage,Pose score)
      :RollingApproach(start,stage,score),origin(start),wall(exit){
        const bool baseValid=valid;valid=false;
        if(!baseValid)return;
        if(!finite(exit)||std::abs(exit.x-start.x)>.001||exit.y<=start.y||
           std::abs(start.heading)>.001||std::abs(exit.heading)>.001||
           stage.x>=exit.x||stage.y<=exit.y)return;
        // First keep the original straight 4.5-inch wall departure. The wall
        // anchor becomes a rolling gate, not a shortened/unmeasured distance.
        for(unsigned i=0;i<=8;++i){const double t=i/8.;path[i]={start.x,float(start.y+(exit.y-start.y)*t),0};}
        // Standard cubic quarter-ellipse tangent construction, fitted entirely
        // between measured wall exit and stand-off. Forward-first, then left.
        constexpr double k=.5522847498307936;
        const double h=score.heading*rad;
        const Pose p1{exit.x,float(exit.y+k*(stage.y-exit.y)),0};
        const double arm=k*(exit.x-stage.x);
        const Pose p2{float(stage.x-arm*std::sin(h)),float(stage.y-arm*std::cos(h)),0};
        for(unsigned i=9;i<=48;++i){const double t=(i-8)/40.,u=1-t;
            path[i]={float(u*u*u*exit.x+3*u*u*t*p1.x+3*u*t*t*p2.x+t*t*t*stage.x),
                     float(u*u*u*exit.y+3*u*u*t*p1.y+3*u*t*t*p2.y+t*t*t*stage.y),0};
        }
        // Existing final-line samples (49..64) and final controller retained.
        arc[0]=0;for(unsigned i=1;i<path.size();++i)arc[i]=arc[i-1]+distance(path[i],path[i-1]);
        valid=RollingApproach::finite(start)&&RollingApproach::finite(stage)&&RollingApproach::finite(score)&&
            distance(path[48],stage)<.001&&distance(path.back(),score)<.001;
    }
    FinalApproachOutput output(Pose actual,Pose target,bool liftReady){
        if(!valid||!finite(actual))return reject("invalid fast preload feedback/path");
        if(!wallComplete){
            const double side=std::abs(actual.x-origin.x);
            const double heading=std::remainder(double(actual.heading),360.);
            if(side>1.0||std::abs(heading)>4.0||actual.y<origin.y-1.0)
                return reject("wall departure corridor");
            if(actual.y<wall.y){
                // Same rolling gains/caps, straight until the actual wall gate.
                const double turn=std::clamp(-1.5*heading,-9.,9.);
                return {true,false,int(std::lround(36.+turn)),int(std::lround(36.-turn))};
            }
            if(actual.y>wall.y+1.0)return reject("wall gate overshoot");
            wallComplete=true;progress=8;
        }
        // No stop or task handoff here; same controller follows the curve/line.
        return RollingApproach::output(actual,target,liftReady);
    }
};
}
