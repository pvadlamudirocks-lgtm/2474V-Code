#include "drive_diagnostics.hpp"
#include "drive_diagnostics_config.hpp"
#include "commissioning_6c.hpp"
#include "pros/motors.h"
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include "pros/error.h"
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cerrno>
#include <algorithm>
namespace robot::diagnostics {
namespace {
Mailbox<Frame> frames;
Mailbox<Command> commands[2];
std::atomic<unsigned> publish_us{0},max_publish_us{0};
constexpr int ports[4]={-6,4,-3,2};
struct Value {double n=NAN; int error=ENODATA;};
template<class F> Value read(F fn){
    errno=0;const auto raw=fn();const int error=errno;const double n=static_cast<double>(raw);
    return {error==0 && std::isfinite(n) && n!=static_cast<double>(PROS_ERR) && n!=4294967295.0?n:NAN,error};
}
// Phase 6A: one short ASCII record per 100 ms. No burst of fragments.
// Positive physical port numbers for health APIs; RPM is physical polarity.
// A failed read is nan (with errno), never silently converted to a zero fault.
// No device writes, changes to serial mode, or locks in the driver task.
void compact(const char* format,...) __attribute__((format(printf,1,2)));
void compact(const char* format,...) {
    char line[160];
    va_list args;va_start(args,format);
    const int n=std::vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n<=0||static_cast<unsigned>(n)>=sizeof(line)||line[n-1]!='\n')return;
    std::fwrite(line,1,static_cast<std::size_t>(n),stdout);
    std::fflush(stdout);
}
void observer(void*) {
    unsigned seq=0, motor_index=0;
    for(;;){
        const unsigned now=pros::millis();
        if constexpr(robot::commissioning::phase6c::powered){
            Frame f{};const bool fresh=frames.read(f)&&now-f.ms<=100u;
            const bool valid=fresh&&(f.valid&1);
            // One bounded record per 100ms, no burst. Result persists after return.
            if(seq%20==0)compact("6E1 CFG seq=%u t=%u target=0/24 start=0/0/0 cap=30 timeout=4000 approved=1 p23_baseline=%d trigger=auton\n",seq,now,static_cast<int>(robot::commissioning::phase6c::p23_baseline));
            else switch(seq%5){
            case 0:compact("6E1 P seq=%u t=%u v=%d state=%u x=%.4g y=%.4g h=%.4g L=%d R=%d dt=%u f=%u\n",
                seq,now,valid,f.native_state,valid?(f.native_state>=2?f.native_x:f.x):NAN,valid?(f.native_state>=2?f.native_y:f.y):NAN,valid?(f.native_state>=2?f.native_heading:f.heading):NAN,f.native_state==1?f.request_l:0,f.native_state==1?f.request_r:0,f.native_elapsed,f.fault);break;
            case 1:compact("6E1 L seq=%u t=%u fresh=%d n=%u e=%.4g P=%.4g I=%.4g D=%.4g raw_est=%.4g\n",
                seq,now,fresh,f.native_pid_samples,f.native_lat_error,f.native_lat_p,f.native_lat_i,f.native_lat_d,f.native_lat_raw);break;
            case 2:compact("6E1 A seq=%u t=%u fresh=%d n=%u e=%.4g P=%.4g I=%.4g D=%.4g raw_est=%.4g\n",
                seq,now,fresh,f.native_pid_samples,f.native_ang_error,f.native_ang_p,f.native_ang_i,f.native_ang_d,f.native_ang_raw);break;
            case 3:compact("6E1 R seq=%u t=%u s=%u nf=%u reason=%u p=%d bits=%u errno=%d e=%.4g eh=%.4g settled=%d settle_ms=%u dt=%u\n",
                seq,now,f.native_state,f.native_fault,f.native_reason,f.native_block_port,f.native_block_faults,f.native_block_errno,
                f.native_error,f.native_heading_error,f.native_settled,f.native_settle_ms,f.native_elapsed);break;
            case 4:{
                const int port=std::abs(ports[motor_index++%4]);
                const auto faults=read([&]{return pros::c::motor_get_faults(port);});
                const auto temp=read([&]{return pros::c::motor_get_temperature(port);});
                const auto amps=read([&]{return pros::c::motor_get_current_draw(port);});
                compact("6E1 M seq=%u t=%u p=%d bits=%.0f T=%.3g I=%.4g errno=%d/%d/%d\n",seq,now,port,faults.n,temp.n,amps.n,faults.error,temp.error,amps.error);break;
            }}
            ++seq;const auto elapsed=pros::millis()-now;pros::delay(elapsed<100u?100u-elapsed:100u);continue;
        }
        // Repeat configuration every two seconds, including after terminal reconnect.
        if(seq%20==0){
            compact("6D CFG t=%u hh=%d sp=%d recovery=0 auton=%d bench=%d test=%d shadow=%d\n",
                now,VALKYRIE_HEADING_HOLD,VALKYRIE_HH_SPEED_PRIORITY,VALKYRIE_6C_NATIVE,VALKYRIE_6C_BENCH,VALKYRIE_6C_TEST,VALKYRIE_6D_SHADOW);
        }else if(seq%2==0){
            Frame f{};const bool fresh=frames.read(f)&&now-f.ms<=100u;
            const bool pose_ok=fresh&&(f.valid&1);
            if constexpr(robot::commissioning::phase6c::native||robot::commissioning::phase6c::shadow){
                compact("6D N shadow=%d t=%u v=%u x=%.3f y=%.3f h=%.3f reqL=%d reqR=%d state=%u nf=%u dt=%u f=%u\n",
                    static_cast<int>(robot::commissioning::phase6c::shadow),
                    now,fresh?f.valid:0u,pose_ok?f.x:NAN,pose_ok?f.y:NAN,pose_ok?f.heading:NAN,
                    f.request_l,f.request_r,f.native_state,f.native_fault,f.native_elapsed,f.fault);
            }else compact("6C P t=%u v=%u x=%.3f y=%.3f h=%.3f L=%d R=%d f=%u mf=%d rec=%d safe=%d R2=%d\n",
                now,fresh?f.valid:0u,pose_ok?f.x:NAN,pose_ok?f.y:NAN,pose_ok?f.heading:NAN,
                f.request_l,f.request_r,f.fault,f.mech_fault,f.recovery_owns,f.bench_safe,f.bench_held);
        }else{
            const int port=std::abs(ports[motor_index++%4]);
            const auto faults=read([&]{return pros::c::motor_get_faults(port);});
            const auto temp=read([&]{return pros::c::motor_get_temperature(port);});
            const auto current=read([&]{return pros::c::motor_get_current_draw(port);});
            const auto rpm=read([&]{return pros::c::motor_get_actual_velocity(port);});
            const auto gear=read([&]{return pros::c::motor_get_gearing(port);});
            compact("6C M t=%u p=%d f=%.0f T=%.1f I=%.0f rpm=%.1f g=%.0f e=%d/%d/%d/%d/%d\n",
                now,port,faults.n,temp.n,current.n,rpm.n,gear.n,
                faults.error,temp.error,current.error,rpm.error,gear.error);
        }
        ++seq;
        const auto elapsed=pros::millis()-now;
        pros::delay(elapsed<100u?100u-elapsed:100u);
    }
}
}
void publish(const Frame& value) noexcept {
    const auto start=pros::micros();frames.publish(value);const auto elapsed=pros::micros()-start;
    publish_us.store(elapsed);if(elapsed>max_publish_us.load())max_publish_us.store(elapsed);
}
void command(unsigned side,int mv,int result,int error) noexcept {
    commands[side].publish({pros::millis(),mv,result,error});
}
void start(){static pros::Task task(observer,nullptr,TASK_PRIORITY_DEFAULT-1,TASK_STACK_DEPTH_DEFAULT,"drive observer");(void)task;}
}
