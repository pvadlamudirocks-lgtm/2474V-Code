#include "motion_log.hpp"
#include "robot_runtime.hpp"
#include "chassis.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>
namespace motion_log {
bool enabled=true;
namespace {
pros::Mutex mutex;
struct Record {const char* name="";double tx=0,ty=0,th=0,sx=0,sy=0;lemlib::Pose last{0,0,0};unsigned started=0,timeout=0,inside=0,settled=0;double overshoot=0;bool valid=false,in_range=false;};
Record record;std::atomic<bool> active{false};
void sample(){
    auto p=chassis.getPose();if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.theta))return;
    record.last=p;record.valid=true;
    const double error=std::hypot(p.x-record.tx,p.y-record.ty),he=std::remainder(record.th-p.theta,360.0);
    const auto now=pros::millis();
    if(error<=.5&&std::abs(he)<=1.5){if(!record.in_range){record.in_range=true;record.inside=now;}if(!record.settled&&now-record.inside>=150)record.settled=now-record.started;}else record.in_range=false;
    const double dx=record.tx-record.sx,dy=record.ty-record.sy,length=std::hypot(dx,dy);
    if(length>0)record.overshoot=std::max(record.overshoot,((p.x-record.sx)*dx+(p.y-record.sy)*dy)/length-length);
}
void service(void*){for(;;){if(active&&mutex.take(0)){if(active){sample();const auto& p=record.last;std::printf("MOTION sample %s ms=%lu valid=%d x=%.3f y=%.3f h=%.2f L127=%d R127=%d\n",record.name,static_cast<unsigned long>(pros::millis()-record.started),record.valid,p.x,p.y,p.theta,robot::native_command(false),robot::native_command(true));}mutex.give();}pros::delay(100);}}
}
void begin(const char* name,double x,double y,double h,unsigned timeout){
    if(!enabled)return;
    mutex.take(TIMEOUT_MAX);record={};record.name=name;record.tx=x;record.ty=y;record.th=h;record.timeout=timeout;record.started=pros::millis();sample();record.sx=record.last.x;record.sy=record.last.y;
    std::printf("MOTION start %s target=(%.3f,%.3f,%.2f) initial=(%.3f,%.3f,%.2f) timeout=%u\n",name,x,y,h,record.last.x,record.last.y,record.last.theta,timeout);
    active=true;mutex.give();static pros::Task task(service,nullptr,TASK_PRIORITY_DEFAULT-1,TASK_STACK_DEPTH_DEFAULT,"motion telemetry");(void)task;
}
void finish(){
    if(!active)return;mutex.take(TIMEOUT_MAX);active=false;sample();
    const auto& p=record.last;const unsigned dt=pros::millis()-record.started;
    const double e=record.valid?std::hypot(p.x-record.tx,p.y-record.ty):NAN,he=record.valid?std::remainder(record.th-p.theta,360.0):NAN;
    const char* why=!robot::autonomous_allowed()?robot::stop_reason():dt>=record.timeout?"deadline_elapsed":e<=.5&&std::abs(he)<=1.5?"return_within_tolerance":"return_outside_tolerance";
    std::printf("MOTION final %s reason=%s ms=%u valid=%d pose=(%.3f,%.3f,%.2f) error_in=%.3f heading_error_deg=%.2f settle_ms=%u overshoot_in=%.3f\n",record.name,why,dt,record.valid,p.x,p.y,p.theta,e,he,record.settled,record.overshoot);std::fflush(stdout);mutex.give();
}
}
