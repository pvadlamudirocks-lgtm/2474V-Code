#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
namespace robot::commissioning::phase6e1 {
// Competition callbacks only publish/revoke permission. The persistent owner
// still owns every motor write. A callback before READY cannot queue motion.
class AutonomousRequest {
    std::atomic<bool> ready_{false}, requested_{false};
public:
    void ready(){ready_.store(true);}
    bool is_ready()const{return ready_.load();}
    bool request(bool enabled_auton){
        const bool ok=ready_.load()&&enabled_auton;
        requested_.store(ok);return ok;
    }
    void revoke(){requested_.store(false);}
    bool authorized(bool enabled_auton)const{return enabled_auton&&requested_.load();}
};
// Legacy R2 trigger retained for existing host regression coverage only.
// One attempt per boot; an unsafe press never starts later without a new release.
class Trigger {
    bool released_=false,attempted_=false;
public:
    bool step(bool eligible,bool held){
        if(!eligible){released_=false;return false;}
        if(!held){released_=true;return false;}
        if(!released_||attempted_)return false;
        released_=false;attempted_=true;return true;
    }
    bool attempted()const{return attempted_;}
};
inline bool motor_fault_clear(std::uint32_t bits,int error){return error==0&&bits==0;}
// Explicit, test-only application-level policy. Does not clear hardware flags.
// At preflight only, acknowledge the exact already-observed bit on P2/P3.
// Any new fault, including recurrence after a clear, is rejected. The same
// persistent bit cannot indicate whether the underlying condition worsens.
class MotorFaultBaseline {
    unsigned known_=0;
public:
    void reset(){known_=0;}
    bool check(int port,std::uint32_t bits,int error,bool acknowledged,bool preflight){
        if(error!=0)return false;
        if(port!=2&&port!=3)return bits==0;
        const unsigned mask=1u<<port;
        if(bits==0){known_&=~mask;return true;}
        if(!acknowledged||bits!=2u)return false;
        if(preflight)known_|=mask;
        return (known_&mask)!=0u;
    }
};
inline bool start_pose_ok(double x,double y,double heading){
    return std::isfinite(x)&&std::isfinite(y)&&std::isfinite(heading)&&
        std::hypot(x,y)<=0.25&&std::abs(std::remainder(heading,360.0))<=1.0;
}
// Observation only, not a new exit condition. Report first 150ms continuously
// within 0.5in radial error and 1.5deg of the original heading.
class Metrics {
    std::uint32_t start_=0,inside_=0;bool in_range_=false;
public:
    double error=24,heading_error=0,x=0,y=0,heading=0;
    unsigned settled_ms=0,samples=0;bool settled=false,valid=false;
    void reset(std::uint32_t now){*this=Metrics{};start_=now;}
    void sample(double x,double y,double heading,std::uint32_t now){
        valid=std::isfinite(x)&&std::isfinite(y)&&std::isfinite(heading);
        if(!valid){in_range_=false;return;}
        ++samples;this->x=x;this->y=y;this->heading=heading;error=std::hypot(x,24-y);heading_error=std::remainder(-heading,360.0);
        if(error<=0.5&&std::abs(heading_error)<=1.5){
            if(!in_range_){inside_=now;in_range_=true;}
            if(!settled&&now-inside_>=150){settled=true;settled_ms=now-start_;}
        }else in_range_=false;
    }
};
}
