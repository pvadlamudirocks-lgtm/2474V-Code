#include "motion_log.hpp"
#include "robot_runtime.hpp"
#include "chassis.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include "pros/screen.hpp"
namespace motion_log {
bool enabled=true;
namespace {
pros::Mutex mutex;
struct Record {
    const char* name=""; Check check=Check::pose;
    double tx=0,ty=0,th=0,sx=0,sy=0;
    lemlib::Pose last{0,0,0};
    unsigned started=0,timeout=0,inside=0,settled=0;
    double overshoot=0;
    bool valid=false,current_valid=false,in_range=false;
};
Record record;std::atomic<bool> active{false};
// Display-only snapshot. The screen task never reads sensors or writes motors.
// All frame writes and copies use the existing logger mutex; rendering is outside it.
struct ScreenFrame {
    Record data;
    unsigned elapsed=0;
    int left=0,right=0;
    const char* status="running";
    bool final=false;
    bool driver=false;
    double lift=0;
    const char* claw="UNKNOWN";
    unsigned waypoint=0;
};
ScreenFrame screen_frame;
unsigned screen_revision=0;
void publish_screen(unsigned elapsed,int left,int right,const char* status,bool final){
    screen_frame={record,elapsed,left,right,status,final};
    ++screen_revision;
}
void draw_screen(const ScreenFrame& f){
    const auto& r=f.data;const auto& p=r.last;
    const double e=r.valid?std::hypot(p.x-r.tx,p.y-r.ty):NAN;
    const double he=r.valid?std::remainder(r.th-p.theta,360.0):NAN;
    pros::screen::set_eraser(0x000000u);
    pros::screen::erase();
    pros::screen::set_pen(0x00FF00u);
    using pros::screen::print;
    if(f.driver){
        print(pros::E_TEXT_LARGE,8,4,"2474V | DRIVER SAMPLE");
        print(pros::E_TEXT_MEDIUM,8,36,"X: %7.3f   Y: %7.3f in",p.x,p.y);
        print(pros::E_TEXT_MEDIUM,8,61,"Heading: %7.2f deg",p.theta);
        print(pros::E_TEXT_LARGE,8,86,"Lift P16: %.2f deg",f.lift);
        print(pros::E_TEXT_MEDIUM,8,125,"Claw command: %s",f.claw);
        print(pros::E_TEXT_MEDIUM,8,150,"R2 waypoint: %u",f.waypoint);
        print(pros::E_TEXT_MEDIUM,8,175,"Time: %u ms   %s",f.elapsed,r.current_valid?"VALID":"INVALID");
        print(pros::E_TEXT_MEDIUM,8,200,"Last recorded driver sample");
        return;
    }
    print(pros::E_TEXT_LARGE,8,4,"2474V | %s",f.final?"FINAL":"RUNNING");
    print(pros::E_TEXT_MEDIUM,8,36,"Routine: %s",r.name);
    print(pros::E_TEXT_MEDIUM,8,61,"X: %7.3f   Y: %7.3f",p.x,p.y);
    print(pros::E_TEXT_MEDIUM,8,86,"Heading: %7.2f deg   %s",p.theta,r.current_valid?"VALID":r.valid?"LAST VALID":"INVALID");
    print(pros::E_TEXT_MEDIUM,8,111,"Target: %.2f, %.2f, %.1f deg",r.tx,r.ty,r.th);
    print(pros::E_TEXT_MEDIUM,8,136,"Error: %.3f in   %.2f deg",e,he);
    print(pros::E_TEXT_MEDIUM,8,161,"Cmd L: %d   R: %d   (of 127)",f.left,f.right);
    print(pros::E_TEXT_MEDIUM,8,186,"Time: %u ms   Overshoot: %.2f in",f.elapsed,r.overshoot);
    print(pros::E_TEXT_MEDIUM,8,211,"%s",f.status);
}
void screen_service(void*){
    unsigned seen=0;
    for(;;){
        ScreenFrame frame;bool redraw=false;
        if(mutex.take(0)){
            if(screen_revision!=seen){frame=screen_frame;seen=screen_revision;redraw=true;}
            mutex.give();
        }
        if(redraw)draw_screen(frame);
        pros::delay(200);
    }
}

void ensure_screen_task(){
    static pros::Task screen_task(screen_service,nullptr,TASK_PRIORITY_DEFAULT-2,TASK_STACK_DEPTH_DEFAULT,"brain telemetry");
    (void)screen_task;
}

bool within(double e,double he){
    return (record.check==Check::heading||e<=.5)&&
           (record.check==Check::position||std::abs(he)<=1.5);
}
void sample(){
    auto p=chassis.getPose();
    record.current_valid=std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.theta);
    if(!record.current_valid){record.in_range=false;return;}
    record.last=p;record.valid=true;
    const double error=std::hypot(p.x-record.tx,p.y-record.ty),he=std::remainder(record.th-p.theta,360.0);
    const auto now=pros::millis();
    if(within(error,he)){
        if(!record.in_range){record.in_range=true;record.inside=now;}
        if(!record.settled&&now-record.inside>=150)record.settled=now-record.started;
    }else record.in_range=false;
    const double dx=record.tx-record.sx,dy=record.ty-record.sy,length=std::hypot(dx,dy);
    if(length>0)record.overshoot=std::max(record.overshoot,((p.x-record.sx)*dx+(p.y-record.sy)*dy)/length-length);
}
void service(void*){
    for(;;){
        if(active&&mutex.take(0)){
            if(active){
                sample();const auto& p=record.last;
                const unsigned elapsed=pros::millis()-record.started;
                const int left=robot::native_command(false),right=robot::native_command(true);
                publish_screen(elapsed,left,right,"running",false);
                std::printf("MOTION sample %s ms=%lu valid=%d x=%.3f y=%.3f h=%.2f L127=%d R127=%d\n",record.name,static_cast<unsigned long>(elapsed),record.current_valid,p.x,p.y,p.theta,left,right);
            }
            mutex.give();
        }
        pros::delay(50);
    }
}
}
void publish_driver_sample(double x,double y,double heading,double lift,const char* claw,unsigned elapsed,unsigned waypoint,bool valid){
    if(!mutex.take(0))return;
    if(!active){
        ScreenFrame f{};
        f.driver=true;f.data.last=lemlib::Pose(x,y,heading);f.data.current_valid=valid;
        f.data.valid=valid;f.lift=lift;f.claw=claw;f.elapsed=elapsed;f.waypoint=waypoint;
        screen_frame=f;++screen_revision;
    }
    mutex.give();
    ensure_screen_task();
}
void begin(const char* name,double x,double y,double h,unsigned timeout,Check check){
    if(!enabled)return;
    mutex.take(TIMEOUT_MAX);
    record={};record.name=name;record.check=check;record.tx=x;record.ty=y;record.th=h;record.timeout=timeout;record.started=pros::millis();
    const auto p=chassis.getPose();record.sx=p.x;record.sy=p.y;sample();
    std::printf("MOTION start %s target=(%.3f,%.3f,%.2f) initial=(%.3f,%.3f,%.2f) timeout=%u check=%s\n",name,x,y,h,record.last.x,record.last.y,record.last.theta,timeout,check==Check::heading?"heading":check==Check::position?"position":"pose");
    publish_screen(0,robot::native_command(false),robot::native_command(true),"running",false);
    active=true;mutex.give();
    static pros::Task task(service,nullptr,TASK_PRIORITY_DEFAULT-1,TASK_STACK_DEPTH_DEFAULT,"motion telemetry");(void)task;
    ensure_screen_task();
}
void finish(){
    if(!active)return;
    mutex.take(TIMEOUT_MAX);active=false;sample();
    const auto& p=record.last;const unsigned dt=pros::millis()-record.started;
    const double e=record.valid?std::hypot(p.x-record.tx,p.y-record.ty):NAN,he=record.valid?std::remainder(record.th-p.theta,360.0):NAN;
    // Native 0.5.6 movement APIs return void; these are observations, not native exit flags.
    const char* why=!robot::autonomous_allowed()?robot::stop_reason():!record.current_valid?"invalid_final_sample":dt>=record.timeout?"deadline_elapsed_observed":within(e,he)?"return_within_tolerance":"return_outside_tolerance";
    std::printf("MOTION final %s reason=%s ms=%u valid=%d last_valid=%d pose=(%.3f,%.3f,%.2f) error_in=%.3f heading_error_deg=%.2f observed_settle_ms=%u overshoot_in=%.3f\n",record.name,why,dt,record.current_valid,record.valid,p.x,p.y,p.theta,e,he,record.settled,record.overshoot);
    publish_screen(dt,robot::native_command(false),robot::native_command(true),why,true);
    std::fflush(stdout);mutex.give();
}
}
