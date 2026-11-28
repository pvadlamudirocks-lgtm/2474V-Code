#include "drive_diagnostics.hpp"
#include "diagnostics_ascii.hpp"
#include "drive_diagnostics_config.hpp"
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
    return {error==0 && std::isfinite(n) && n!=static_cast<double>(PROS_ERR)?n:NAN,error};
}
// Formatter reused from the corrected, read-only EZ observer (bounded ASCII,
// whole-token fragmentation, repeated metadata, no transmitted NUL bytes).
AsciiFormatter formatter([](const char* p,std::size_t n){return std::fwrite(p,1,n,stdout);});
// Keep stage names machine-readable as one token even when they contain spaces.
void stage_token(const char* input,char (&out)[96]) {
    unsigned i=0;for(;input&&input[i]&&i<sizeof(out)-1;++i){
        const unsigned char c=input[i];out[i]=(c>=33&&c<=126)?static_cast<char>(c):'_';
    }out[i]=0;
}
void observer(void*) {
    unsigned seq=0,last_slow=0,previous_report_us=0,missed=0;
    Frame previous{};bool previous_ok=false;unsigned last_sample=0;
    double last_counts[4]={NAN,NAN,NAN,NAN};std::uint32_t last_encoder_ms[4]={};
    formatter.line("LL_DRIVE type=CONFIG seq=0 ms=%u v=1 fast_ms=200 slow_ms=1000 heading_hold=%d hh_speed_priority=%d ports=-6/4/-3/2 physical_blue_rpm=600 wheel_rpm=450 wheel_in=2.75 raw_counts_per_motor_rev_assumed=300 invalid=nan raw_counts_sign=physical_positive command_scope=group_return_not_per_motor_ack\n",static_cast<unsigned>(pros::millis()),VALKYRIE_HEADING_HOLD,VALKYRIE_HH_SPEED_PRIORITY);
    for(;;){
        const auto started=pros::micros();const unsigned now=pros::millis();++seq;
        const unsigned interval=last_sample?now-last_sample:0;last_sample=now;
        if(interval>=400)missed+=interval/200-1;
        Frame f{};const bool coherent=frames.read(f);const bool fresh=coherent&&now-f.ms<=100;
        const bool pose_ok=fresh&&(f.valid&1);
        const double speed=pose_ok&&previous_ok&&f.ms!=previous.ms?
            std::hypot(f.x-previous.x,f.y-previous.y)*1000.0/(f.ms-previous.ms):NAN;
        previous=f;previous_ok=pose_ok;
        char stage[96],input_stage[96];stage_token(f.stage,stage);stage_token(f.input_stage,input_stage);
        formatter.line("LL_DRIVE type=INPUT seq=%u ms=%u frame_ms=%u frame_age_ms=%u coherent=%d fresh=%d valid_mask=%u LY=%d RX=%d forward=%d turn=%d mixL=%d mixR=%d baseL_mv=%d baseR_mv=%d hhL_mv=%d hhR_mv=%d reqL_mv=%d reqR_mv=%d active=%d coast=%d fault=%u stage=%s\n",seq,now,f.ms,now-f.ms,coherent,fresh,f.valid,f.raw_y,f.raw_x,f.forward,f.turn,f.mix_l,f.mix_r,f.baseline_l,f.baseline_r,f.hh_l,f.hh_r,f.request_l,f.request_r,f.active,f.coast,f.fault,stage);
        formatter.line("LL_DRIVE type=SAFETY seq=%u ms=%u controller=%d A=%d input_stage=%s input_errno=%d watchdog_zero_ack=%d Y=%d buttons_valid=%d\n",seq,now,f.controller,f.stop_a,input_stage,f.input_error,f.zero_ack,f.y_button,f.buttons_valid);
        formatter.line("LL_DRIVE type=MECH seq=%u ms=%u initialized=%d session_active=%d P16_deg=%.3f liftmode=%d liftresult=%d claw_known=%d claw_open=%d mechfault=%d preset=%d L1=%d L2=%d DOWN=%d R1=%d B=%d X=%d\n",seq,now,f.mech_initialized,f.mech_session,f.mech_initialized?f.p16_deg:NAN,f.lift_mode,f.lift_result,f.claw_known,f.claw_open,f.mech_fault,f.preset_accepted,f.l1,f.l2,f.down,f.r1,f.b,f.x_button);
        formatter.line("LL_DRIVE type=CONTROL seq=%u ms=%u hh_enabled=%d hh_engaged=%d target_deg=%.4f error_deg=%.4f rate_dps=%.4f correction_mv=%d at_valid=%d at_rate_valid=%d pitch_deg=%.4f roll_deg=%.4f pitch_dps=%.4f roll_dps=%.4f recovery_state=%d recovery_owns=%d recovery_proposed_mv=%d recovery_arm=%d\n",seq,now,VALKYRIE_HEADING_HOLD,f.hh_engaged,f.target,f.error,f.rate,f.correction,f.at_valid,f.at_rate_valid,f.pitch,f.roll,f.pitch_rate,f.roll_rate,f.recovery_state,f.recovery_owns,f.recovery_proposed,f.recovery_arm);
        double rpm_sum=0,corrected_sum=0,count_ips_sum=0;bool rpm_ok=true,gear_ok=true;
        for(unsigned i=0;i<4;++i){
            const int port=ports[i],physical=std::abs(port);
            const auto mv=read([&]{return pros::c::motor_get_voltage(port);});
            const auto rpm=read([&]{return pros::c::motor_get_actual_velocity(port);});
            const auto current=read([&]{return pros::c::motor_get_current_draw(port);});
            std::uint32_t encoder_at=0;
            const auto counts=read([&]{return pros::c::motor_get_raw_position(physical,&encoder_at);});
            const unsigned encoder_dt=encoder_at-last_encoder_ms[i];
            const double count_ips=std::isfinite(counts.n)&&std::isfinite(last_counts[i])&&encoder_dt>0&&encoder_dt<=1000?
                (port<0?-1:1)*(counts.n-last_counts[i])*1000.0/encoder_dt/300.0*0.75*2.75*3.14159265358979323846:NAN;
            last_counts[i]=counts.n;last_encoder_ms[i]=encoder_at;count_ips_sum+=count_ips;
            const auto torque=read([&]{return pros::c::motor_get_torque(port);});
            const auto power=read([&]{return pros::c::motor_get_power(port);});
            const auto faults=read([&]{return pros::c::motor_get_faults(port);});
            const auto flags=read([&]{return pros::c::motor_get_flags(port);});
            const auto gear=read([&]{return pros::c::motor_get_gearing(port);});
            const double nominal=gear.n==0?100:gear.n==1?200:gear.n==2?600:NAN;
            rpm_ok=rpm_ok&&std::isfinite(rpm.n);gear_ok=gear_ok&&gear.n==2;
            rpm_sum+=rpm.n;corrected_sum+=rpm.n*600.0/nominal;
            Command cmd{};const bool known=commands[i/2].read(cmd);
            const double applied=known&&cmd.result==1&&!cmd.error?cmd.mv:NAN;
            formatter.line("LL_DRIVE type=MOTOR seq=%u ms=%u port=%d signed_port=%d cmd_known=%d cmd_ms=%u cmd_age_ms=%u req_mv=%d applied_software_mv=%.0f electrical_request_mv=%d write_result=%d write_errno=%d reported_mv=%.0f rpm=%.4f current_ma=%.0f encoder_counts=%.0f encoder_ms=%u torque_nm=%.4f power_w=%.4f faults=%.0f flags=%.0f gear_enum=%.0f err=%d/%d/%d/%d/%d/%d/%d/%d/%d\n",seq,now,physical,port,known,cmd.ms,now-cmd.ms,cmd.mv,applied,port<0?-cmd.mv:cmd.mv,cmd.result,cmd.error,mv.n,rpm.n,current.n,counts.n,static_cast<unsigned>(encoder_at),torque.n,power.n,faults.n,flags.n,gear.n,mv.error,rpm.error,current.error,counts.error,torque.error,power.error,faults.error,flags.error,gear.error);
            if(!last_slow||now-last_slow>=1000){
                const auto temp=read([&]{return pros::c::motor_get_temperature(port);});
                const auto units=read([&]{return pros::c::motor_get_encoder_units(port);});
                const auto brake=read([&]{return pros::c::motor_get_brake_mode(port);});
                const auto current_limit=read([&]{return pros::c::motor_get_current_limit(port);});
                const auto voltage_limit=read([&]{return pros::c::motor_get_voltage_limit(port);});
                formatter.line("LL_DRIVE type=HEALTH seq=%u ms=%u port=%d temperature_c=%.3f gear_enum=%.0f units_enum=%.0f brake_enum=%.0f current_limit_ma=%.0f voltage_limit_mv=%.0f err=%d/%d/%d/%d/%d/%d\n",seq,now,physical,temp.n,gear.n,units.n,brake.n,current_limit.n,voltage_limit.n,temp.error,gear.error,units.error,brake.error,current_limit.error,voltage_limit.error);
            }
        }
        const double factor=0.75*2.75*3.14159265358979323846/60.0;
        const double encoder_ips=rpm_ok?rpm_sum/4*factor:NAN;
        formatter.line("LL_DRIVE type=PERF seq=%u ms=%u sample_dt_ms=%u driver_loop_us=%u driver_period_ms=%u publish_us=%u max_publish_us=%u read_emit_us=%u previous_report_us=%u missed_intervals=%u io_errors=%u format_errors=%u gear_blue_ok=%d encoder_ips_assume_blue=%.4f encoder_ips_corrected_assume_physical_blue=%.4f raw_count_ips_assume_300=%.4f pose_ok=%d x_in=%.4f y_in=%.4f heading_deg=%.4f odom_ips=%.4f\n",seq,now,interval,f.loop_us,f.period_ms,publish_us.load(),max_publish_us.load(),static_cast<unsigned>(pros::micros()-started),previous_report_us,missed,formatter.io_errors,formatter.format_errors,gear_ok,encoder_ips,corrected_sum/4*factor,count_ips_sum/4,pose_ok,pose_ok?f.x:NAN,pose_ok?f.y:NAN,pose_ok?f.heading:NAN,speed);
        const auto mv=read([]{return pros::c::battery_get_voltage();});
        const auto ma=read([]{return pros::c::battery_get_current();});
        formatter.line("LL_DRIVE type=POWER seq=%u ms=%u battery_mv=%.0f battery_ma=%.0f err=%d/%d\n",seq,now,mv.n,ma.n,mv.error,ma.error);
        if(!last_slow||now-last_slow>=1000){last_slow=now;
            const auto capacity=read([]{return pros::c::battery_get_capacity();});
            const auto temp=read([]{return pros::c::battery_get_temperature();});
            formatter.line("LL_DRIVE type=BATTERY seq=%u ms=%u voltage_mv=%.0f current_ma=%.0f capacity_pct=%.3f temperature_c=%.3f err=%d/%d/%d/%d\n",seq,now,mv.n,ma.n,capacity.n,temp.n,mv.error,ma.error,capacity.error,temp.error);
        }
        std::fflush(stdout);previous_report_us=pros::micros()-started;
        const auto elapsed=pros::millis()-now;pros::delay(elapsed<200?200-elapsed:1);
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
