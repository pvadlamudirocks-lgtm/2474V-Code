#pragma once
#include "lemlib/pid.hpp"
namespace robot::commissioning {
// Read-only access via protected member pointers: no downcast, layout aliasing,
// PID update/reset, or mutation. Bound to the installed LemLib 0.5.6 PID header.
class PidReadAccess:public lemlib::PID {
public:
    static float error(const lemlib::PID& p){return p.*(&PidReadAccess::prevError);}
    static float integral_value(const lemlib::PID& p){return p.*(&PidReadAccess::integral);}
    static float kp(const lemlib::PID& p){return p.*(&PidReadAccess::kP);}
    static float ki(const lemlib::PID& p){return p.*(&PidReadAccess::kI);}
    static float kd(const lemlib::PID& p){return p.*(&PidReadAccess::kD);}
};
struct PidTrace {
    float error=0,p=0,i=0,d=0,raw_reconstructed=0,previous=0;unsigned samples=0;
    void sample(const lemlib::PID& pid){
        error=PidReadAccess::error(pid);p=error*PidReadAccess::kp(pid);
        i=PidReadAccess::integral_value(pid)*PidReadAccess::ki(pid);
        d=(error-previous)*PidReadAccess::kd(pid);raw_reconstructed=p+i+d;
        previous=error;++samples;
    }
};
}
