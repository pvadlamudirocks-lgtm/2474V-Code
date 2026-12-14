#include "quiet_match.hpp"
#include "motor_health.hpp"
#include "continuity.hpp"
#include "drive_diagnostics.hpp"
#include "pinnacle_logger.hpp"
#include "rapid_calibration.hpp"
#include "pinnacle_offline.hpp"
#include <array>
#include "telemetry_queue.hpp"
#include "motion_log.hpp"
#include "powered_test_menu.hpp"
#include "pros/misc.hpp"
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
struct Recovery{char text[64]{};unsigned when=0;};robot::diagnostics::Mailbox<Recovery> recovery_mailbox;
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
    bool driver=true;
    char mode[24]="STARTUP",fault[64]="unknown",instruction[96]="",recovery[64]="none",rejection[64]="";
    bool drive=false,mechanism=false,odometry=false,status_seen=false;double latest_lift=NAN;unsigned step=0,accepted=0,optional=0,session=0;
    std::array<robot::pinnacle::Pose,96> trail{};unsigned trail_count=0;dashboard::Field field{};
    double lift=0;
    const char* claw="UNKNOWN";
    unsigned waypoint=0;
};
ScreenFrame screen_frame;
unsigned screen_revision=0;
void publish_screen(unsigned elapsed,int left,int right,const char* status,bool final){
    screen_frame.data=record;screen_frame.elapsed=elapsed;screen_frame.left=left;screen_frame.right=right;screen_frame.status=status;screen_frame.final=final;screen_frame.driver=true;
    ++screen_revision;
}
void draw_screen(const ScreenFrame& f){
    const auto& r=f.data;const auto& p=r.last;
    const double e=r.valid?std::hypot(p.x-r.tx,p.y-r.ty):NAN;
    const double he=r.valid?std::remainder(r.th-p.theta,360.0):NAN;
    static bool first=true,was_driver=false;
    if(first||was_driver!=f.driver||!f.driver){pros::screen::set_eraser(0);pros::screen::erase();first=false;}
    was_driver=f.driver;
    pros::screen::set_pen(0x00FF00u);
    using pros::screen::print;
    if(f.driver){
        pros::screen::set_pen(0);pros::screen::fill_rect(0,27,247,239);pros::screen::fill_rect(248,19,479,259);
        pros::screen::set_pen(0x22DDCCu);
        print(pros::E_TEXT_LARGE,6,2,"2474V VALKYRIE");print(pros::E_TEXT_SMALL,385,3,"MOTORS");
        print(pros::E_TEXT_SMALL,6,29,"%s | ODOM %s",f.mode,f.odometry?"VALID":"INVALID");
        if(r.current_valid)print(pros::E_TEXT_MEDIUM,6,48,"X %.2f  Y %.2f",p.x,p.y);else print(pros::E_TEXT_MEDIUM,6,48,"X --   Y --");
        print(pros::E_TEXT_MEDIUM,6,70,"Heading %.2f",p.theta);
        print(pros::E_TEXT_MEDIUM,6,92,"P16 %.2f  %s",f.lift,f.claw);
        print(pros::E_TEXT_SMALL,6,116,"Drive %s  Mechanisms %s",f.drive?"READY":"FAULT",f.mechanism?"READY":"UNAVAILABLE");
        print(pros::E_TEXT_SMALL,6,134,"Device mask P8/9/10/18: %X",f.optional);
        print(pros::E_TEXT_SMALL,6,151,"Fault/status: %.31s",f.fault);
        print(pros::E_TEXT_SMALL,6,168,"%s: %.31s",f.rejection[0]?"REJECT":"Recovery",f.rejection[0]?f.rejection:f.recovery);
        if(f.accepted)print(pros::E_TEXT_SMALL,6,186,"Last #%u lift %.2f step %u",f.accepted,f.latest_lift,f.step);else print(pros::E_TEXT_SMALL,6,186,"No accepted measurement; step %u",f.step);
        print(pros::E_TEXT_SMALL,6,204,"%.34s",f.instruction);
        print(pros::E_TEXT_SMALL,6,217,"%.34s",std::strlen(f.instruction)>34?f.instruction+34:"");
        const auto event=robot::continuity::ledger.latest(pros::millis());
        if(event.count)print(pros::E_TEXT_SMALL,6,229,"E%u %.15s n%u P%u",unsigned(event.code),robot::continuity::names[unsigned(event.code)],event.count,event.detail);
        const auto stats=telemetry::stats();
        print(pros::E_TEXT_SMALL,6,240,"Log drop %u trunc %u err %u",stats.dropped,stats.truncated,stats.write_failures);
        pros::screen::set_pen(0x334455u);pros::screen::draw_rect(248,36,478,238);
        print(pros::E_TEXT_SMALL,250,20,"%s",dashboard::valid(f.field)?"SURVEYED FIELD FRAME":"LOCAL ODOM / FIELD UNVERIFIED");
        if(!r.current_valid){print(pros::E_TEXT_MEDIUM,260,138,"POSITION UNAVAILABLE");return;}
        for(int offset=-80;offset<=80;offset+=40){pros::screen::draw_line(250,138+offset,476,138+offset);pros::screen::draw_line(360+offset,38,360+offset,236);}
        auto line=[](dashboard::Pixel a,dashboard::Pixel b){if(dashboard::visible(a)&&dashboard::visible(b))pros::screen::draw_line(a.x,a.y,b.x,b.y);};
        if(dashboard::valid(f.field)){
            const auto v=f.field;
            line(dashboard::fieldXY(v,v.min_x,v.min_y),dashboard::fieldXY(v,v.max_x,v.min_y));line(dashboard::fieldXY(v,v.max_x,v.min_y),dashboard::fieldXY(v,v.max_x,v.max_y));
            line(dashboard::fieldXY(v,v.max_x,v.max_y),dashboard::fieldXY(v,v.min_x,v.max_y));line(dashboard::fieldXY(v,v.min_x,v.max_y),dashboard::fieldXY(v,v.min_x,v.min_y));
            for(const auto& landmark:v.landmarks)if(landmark.verified){const auto q=dashboard::fieldXY(v,landmark.x,landmark.y);if(dashboard::visible(q))print(pros::E_TEXT_SMALL,q.x,q.y,"%.12s",landmark.name);}
        }
        pros::screen::set_pen(0x55CC66u);
        for(unsigned i=1;i<f.trail_count;++i)line(dashboard::project(f.field,f.trail[i-1].x,f.trail[i-1].y,p.x,p.y),dashboard::project(f.field,f.trail[i].x,f.trail[i].y,p.x,p.y));
        const auto plan=robot::pinnacle::authoredPlan();
        pros::screen::set_pen(0xEEAA33u);
        for(unsigned i=1;plan.stages&&i<plan.count&&i<64;++i){const auto a=plan.stages[i-1].target,b=plan.stages[i].target;if(robot::pinnacle::finite(a)&&robot::pinnacle::finite(b))line(dashboard::project(f.field,a.x,a.y,p.x,p.y),dashboard::project(f.field,b.x,b.y,p.x,p.y));}
        print(pros::E_TEXT_SMALL,250,237,"green=trail amber=plan UNQUALIFIED");
        pros::screen::set_pen(0x33DDFFu);
        const double xs[]{-7,6.5,6.5,-7},ys[]{8.75,8.75,-6.75,-6.75};
        auto body=[&](double x,double y){const double h=p.theta*3.141592653589793/180.;return dashboard::project(f.field,p.x+x*std::cos(h)+y*std::sin(h),p.y-x*std::sin(h)+y*std::cos(h),p.x,p.y);};
        for(int i=0;i<4;++i)line(body(xs[i],ys[i]),body(xs[(i+1)%4],ys[(i+1)%4]));
        const double h=p.theta*3.141592653589793/180.;
        line(dashboard::project(f.field,p.x,p.y,p.x,p.y),dashboard::project(f.field,p.x+12*std::sin(h),p.y+12*std::cos(h),p.x,p.y));
        print(pros::E_TEXT_SMALL,250,223,"chassis only; claw unqualified");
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
void draw_motor_screen(){
    using pros::screen::print;namespace mh=robot::motor_health;
    pros::screen::set_pen(0);pros::screen::fill_rect(0,0,479,271);pros::screen::set_pen(0x22DDCC);
    print(pros::E_TEXT_MEDIUM,6,3,"2474V MOTORS                 BACK");
    print(pros::E_TEXT_SMALL,6,27,"PORT F=current H=history DECODE / AVAIL / RECOVERY");
    for(unsigned i=0;i<mh::ports.size();++i){mh::Sample m;const bool have=mh::read(i,m);const bool fresh=have&&pros::millis()-m.ms<=1000;const auto d=mh::classify(m,i<4?65:50);pros::screen::set_pen(mh::active(mh::ports[i])?0xFF7755:0xBBEEDD);
        if(!fresh){print(pros::E_TEXT_SMALL,6,45+22*i,"P%-2d --     NO FRESH DATA   UNKNOWN",mh::ports[i]);continue;}
        print(pros::E_TEXT_SMALL,6,45+22*i,"P%-2u F%02X H%02X %-13.13s %-12.12s %s",m.port,m.faults,mh::fault_history_mask[i].load(),!m.device||m.errors&1?"NO DATA":mh::fault_name(m.faults),mh::state_name(d.state),d.electrical?"STOP ACTIVE":i<4&&robot::driver_telemetry_paused()?"NEUTRAL":d.state==mh::State::telemetry?"WAIT READ":mh::read_errors[i].load()?"RECOVERED":"READY");
    }
    pros::screen::set_pen(0xAAAAAA);print(pros::E_TEXT_SMALL,6,227,"T=hot HB=bridge OC=current BOC=bridge current ?=unknown");print(pros::E_TEXT_SMALL,6,240,"%s",robot::driver_telemetry_paused()?"DRIVE READ HOLD: fresh health + neutral required":"Tap header for pose. Reduced drive: UNQUALIFIED/OFF.");
}
void screen_service(void*){
    unsigned seen=0; ScreenFrame frame;bool motor_page=false;
    namespace menu=robot::test_menu;
    unsigned candidate=unsigned(menu::Test::stationary);
    const auto current=[](){return menu::Mode{pros::competition::is_connected()!=0,pros::competition::is_competition_switch()!=0,
        pros::competition::is_field_control()!=0,pros::competition::is_autonomous()!=0,pros::competition::is_disabled()!=0};};
    for(;;){
        bool redraw=false;
        if(mutex.take(0)){
            if(screen_revision!=seen){frame=screen_frame;seen=screen_revision;redraw=true;}
            mutex.give();
        }
        if(redraw&&!motor_page){
            Recovery event;if(recovery_mailbox.read(event))std::snprintf(frame.recovery,sizeof(frame.recovery),"%s",event.text);
            draw_screen(frame);pros::screen::set_pen(0);pros::screen::fill_rect(0,254,479,271);
            if constexpr(menu::enabled){
                if(frame.driver&&menu::maySelect(current())){
                    pros::screen::set_pen(0);pros::screen::fill_rect(0,202,247,226);
                    pros::screen::set_pen(0x55DDDD);
                    pros::screen::print(pros::E_TEXT_SMALL,6,204,"Choose: %s",menu::name(menu::Test(candidate)));
                    pros::screen::print(pros::E_TEXT_SMALL,6,217,"Armed: %s",menu::name(menu::selection.pending(pros::millis())));
                    // Use the visible right-hand panel, well inside the display area.
                    pros::screen::set_pen(0);pros::screen::fill_rect(248,28,479,222);
                    pros::screen::set_pen(0x55DDDD);
                    pros::screen::print(pros::E_TEXT_SMALL,255,29,"DIAGNOSTIC TESTS");
                    const char* labels[]{"PREV","NEXT","ARM SELECTED","CLEAR","REPLAY"};
                    for(int i=0;i<5;++i){
                        const int y=48+33*i;
                        pros::screen::set_pen(i==2?0x225544u:0x173438u);
                        pros::screen::fill_rect(252,y,475,y+28);
                        pros::screen::set_pen(0x55DDDD);
                        pros::screen::draw_rect(252,y,475,y+28);
                        pros::screen::print(pros::E_TEXT_MEDIUM,262,y+4,"%s",labels[i]);
                    }
                }
            }else if((std::strcmp(frame.mode,"CALIBRATION")==0||std::strcmp(frame.mode,"PASSIVE CAL")==0)&&frame.session){
                const char* labels[]{"GUIDED","FREE","RETRY","UNDO","REVIEW","RESET"};pros::screen::set_pen(0x55DDDD);
                for(int i=0;i<6;++i)pros::screen::print(pros::E_TEXT_SMALL,i*80+3,255,"%s",labels[i]);
            }
        }
        if(motor_page)draw_motor_screen();
        static bool down_before=false;
        const auto touch=pros::screen::touch_status();
        const bool down=touch.touch_status==pros::E_TOUCH_PRESSED||touch.touch_status==pros::E_TOUCH_HELD;
        if(down&&!down_before&&touch.x>=300&&touch.y>=0&&touch.y<=26){motor_page=!motor_page;if(!motor_page){pros::screen::set_pen(0);pros::screen::fill_rect(0,0,479,271);draw_screen(frame);seen=0;}}
        if constexpr(menu::enabled){
            if(!motor_page&&frame.driver&&down&&!down_before&&touch.x>=252&&touch.x<=475&&touch.y>=48&&touch.y<=208&&((touch.y-48)%33)<=28&&menu::maySelect(current())){
                const int button=(touch.y-48)/33;
                switch(button){
                case 0: case 1: {
                    menu::selection.clear(); // changing the candidate cancels the previous arm
                    const unsigned last=unsigned(menu::Test::count)-1;
                    candidate=button==0?(candidate==1?last:candidate-1):(candidate==last?1:candidate+1);
                    break;
                }
                case 2: {
                    const auto test=menu::Test(candidate);
                    const bool valid=frame.drive&&frame.odometry&&(test!=menu::Test::segment||menu::validSegment(menu::segment_trial));
                    const bool armed=valid&&menu::selection.arm(test,pros::millis(),current());
                    if(!armed)menu::selection.clear();
                    telemetry::printf("TEST SELECT %s %s via Brain; selection only\n",menu::name(test),armed?"armed":"rejected");
                    break;
                }
                case 3: menu::selection.clear();telemetry::printf("TEST SELECT cleared via Brain\n");break;
                case 4: telemetry::request_auton_replay();break;
                }
                seen=0;
            }
        }else if(!motor_page&&down&&!down_before&&touch.x>=0&&touch.x<480&&touch.y>=254&&touch.y<=271&&(std::strcmp(frame.mode,"CALIBRATION")==0||std::strcmp(frame.mode,"PASSIVE CAL")==0)&&frame.session){const int actions[]{1,2,4,3,6,5};rapid::post_ui_action(frame.session,actions[touch.x/80]);}
        down_before=down;
        pros::delay(200);
    }
}

void ensure_screen_task(){
    if constexpr(robot::quiet_match::enabled)return; // do not paint over native competition screens
    static pros::Task screen_task(screen_service,nullptr,TASK_PRIORITY_DEFAULT-2,TASK_STACK_DEPTH_DEFAULT,"brain telemetry");
    if(!static_cast<pros::task_t>(screen_task)){static bool noted=false;if(!noted){noted=true;robot::continuity::ledger.note(robot::continuity::Code::task_display,pros::millis(),robot::continuity::Effect::local);}}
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
                static unsigned output_at=0;
                if(pros::millis()-output_at>=rapid::detail_interval_ms||robot::pinnacle::rawDiagnostics()){output_at=pros::millis();telemetry::printf("MOTION sample %s ms=%lu valid=%d x=%.3f y=%.3f h=%.2f L127=%d R127=%d\n",record.name,static_cast<unsigned long>(elapsed),record.current_valid,p.x,p.y,p.theta,left,right);}
            }
            mutex.give();
        }
        pros::delay(50);
    }
}
}
void initialize_display(){ensure_screen_task();static pros::Task task(service,nullptr,TASK_PRIORITY_DEFAULT-1,TASK_STACK_DEPTH_DEFAULT,"motion telemetry");(void)task;}
void publish_driver_sample(double x,double y,double heading,double lift,const char* claw,unsigned elapsed,unsigned waypoint,bool valid){
    if constexpr(robot::quiet_match::enabled)return;
    if(!mutex.take(0))return;
    if(!active){
        ScreenFrame f=screen_frame;
        f.driver=true;f.data.last=lemlib::Pose(x,y,heading);f.data.current_valid=valid;
        f.data.valid=valid;f.lift=lift;f.claw=claw;f.elapsed=elapsed;f.waypoint=waypoint;
        if(valid){if(f.trail_count==f.trail.size()){for(unsigned i=1;i<f.trail_count;++i)f.trail[i-1]=f.trail[i];--f.trail_count;}f.trail[f.trail_count++]={f.data.last.x,f.data.last.y,f.data.last.theta};}
        screen_frame=f;++screen_revision;
    }
    mutex.give();
    ensure_screen_task();
}
void publish_recovery(const char* event){Recovery r;std::snprintf(r.text,sizeof(r.text),"%s",event);r.when=pros::millis();recovery_mailbox.publish(r);}
void configure_field(dashboard::Field field){if(!mutex.take(0))return;screen_frame.field=dashboard::valid(field)?field:dashboard::Field{};mutex.give();}
void publish_dashboard(const char* mode,const char* fault,bool drive,bool mechanism,bool odometry,const char* instruction,unsigned step,unsigned accepted,unsigned optional,double latest_lift,const char* rejection,unsigned session){
 if constexpr(robot::quiet_match::enabled)return;
 if(!mutex.take(0))return;
 auto& f=screen_frame;

 std::snprintf(f.mode,sizeof(f.mode),"%s",mode);std::snprintf(f.fault,sizeof(f.fault),"%s",fault);
 std::snprintf(f.instruction,sizeof(f.instruction),"%s",instruction);std::snprintf(f.rejection,sizeof(f.rejection),"%s",rejection);
 f.session=session;f.status_seen=true;if(!active)f.driver=true;f.latest_lift=latest_lift;f.drive=drive;f.mechanism=mechanism;f.odometry=odometry&&f.data.current_valid;f.step=step;f.accepted=accepted;f.optional=optional;
 ++screen_revision;mutex.give();ensure_screen_task();
}void begin(const char* name,double x,double y,double h,unsigned timeout,Check check){
    if(!enabled)return;
    if(!mutex.take(0))return;
    record={};record.name=name;record.check=check;record.tx=x;record.ty=y;record.th=h;record.timeout=timeout;record.started=pros::millis();
    const auto p=chassis.getPose();record.sx=p.x;record.sy=p.y;sample();
    telemetry::printf("MOTION start %s target=(%.3f,%.3f,%.2f) initial=(%.3f,%.3f,%.2f) timeout=%u check=%s\n",name,x,y,h,record.last.x,record.last.y,record.last.theta,timeout,check==Check::heading?"heading":check==Check::position?"position":"pose");
    publish_screen(0,robot::native_command(false),robot::native_command(true),"running",false);
    active=true;mutex.give();

    ensure_screen_task();
}
void finish(){
    if(!active)return;
    active=false;if(!mutex.take(0))return;sample();
    const auto& p=record.last;const unsigned dt=pros::millis()-record.started;
    const double e=record.valid?std::hypot(p.x-record.tx,p.y-record.ty):NAN,he=record.valid?std::remainder(record.th-p.theta,360.0):NAN;
    // Native 0.5.6 movement APIs return void; these are observations, not native exit flags.
    const char* why=!robot::autonomous_allowed()?robot::stop_reason():!record.current_valid?"invalid_final_sample":dt>=record.timeout?"deadline_elapsed_observed":within(e,he)?"return_within_tolerance":"return_outside_tolerance";
    telemetry::printf("MOTION final %s reason=%s ms=%u valid=%d last_valid=%d pose=(%.3f,%.3f,%.2f) error_in=%.3f heading_error_deg=%.2f observed_settle_ms=%u overshoot_in=%.3f\n",record.name,why,dt,record.current_valid,record.valid,p.x,p.y,p.theta,e,he,record.settled,record.overshoot);
    publish_screen(dt,robot::native_command(false),robot::native_command(true),why,true);
    mutex.give();
}
}
