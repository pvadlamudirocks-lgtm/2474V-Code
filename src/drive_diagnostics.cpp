#include "drive_diagnostics.hpp"
#include "main.h"
#include "navigation.hpp"
#include "nav_diagnostics.hpp"
#include "subsystems.hpp"
#include "EZ-Template/navigation_hooks.hpp"
#include "EZ-Template/motion_output_safety.hpp"
#include "pros/apix.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cerrno>
#include <algorithm>

namespace {
static_assert(std::atomic<unsigned>::is_always_lock_free && std::atomic<int>::is_always_lock_free && std::atomic<bool>::is_always_lock_free,
              "Diagnostic publication must not introduce hidden locks");
constexpr int ports[4]={6,4,3,2}, expected_signed[4]={-6,4,-3,2};
std::atomic<bool> active{false};
std::atomic<unsigned> epoch{0}, observer_dropped{0};
struct MotorMailbox {
  std::atomic<bool> busy{false};
  std::atomic<unsigned> seq{0}, at{0}, session{0};
  std::atomic<int> mv{0}, result{0}, error{0}, signed_port{0};
} command[4];
struct InputMailbox {
  std::atomic<unsigned> seq{0}, at{0}, session{0};
  std::atomic<int> ly{0},rx{0},forward{0},turn{0},left{0},right{0},coast{0};
} inputs;
std::atomic<unsigned> loop_ms{0},loop_period{0},loop_at{0},max_loop_ms{0},max_loop_period{0};
std::atomic<int> lift_state{0};
unsigned previous_loop=0; // Driver caller only; reset after competition cleanup.
struct Command { bool known=false; unsigned at=0; int mv=0,result=0,error=0,signed_port=0; };
Command read_command(unsigned i,unsigned session) {
  auto& m=command[i]; const unsigned before=m.seq.load(); Command c;
  if (!before || (before&1)) return c;
  c.at=m.at.load();c.mv=m.mv.load();c.result=m.result.load();c.error=m.error.load();c.signed_port=m.signed_port.load();
  c.known=m.session.load()==session && before==m.seq.load();return c;
}
struct Input { bool valid=false; unsigned at=0;int ly=0,rx=0,forward=0,turn=0,left=0,right=0,coast=0; };
Input read_input(unsigned session) {
  const unsigned before=inputs.seq.load();Input r;
  if(!before || (before&1))return r;
  r.at=inputs.at.load();r.ly=inputs.ly.load();r.rx=inputs.rx.load();r.forward=inputs.forward.load();r.turn=inputs.turn.load();
  r.left=inputs.left.load();r.right=inputs.right.load();r.coast=inputs.coast.load();
  r.valid=inputs.session.load()==session && before==inputs.seq.load() && r.ly>=-127 && r.ly<=127 && r.rx>=-127 && r.rx<=127;return r;
}
struct Value { double n=NAN; int error=ENODATA; };
template<class F> Value read(F fn) {
  errno=0;const auto raw=fn();const int error=errno;const double n=static_cast<double>(raw);
  return {error==0 && std::isfinite(n) && n!=static_cast<double>(PROS_ERR)?n:NAN,error};
}
Value absent(){return {NAN,ENODEV};}
bool valid(Value v){return std::isfinite(v.n);}
struct MotorSample {
  int signed_port=0;Value connected, rpm, mv, ma, encoder, power, torque, faults, flags, hot;
  std::uint32_t encoder_at=0; Command requested;
};
MotorSample read_motor(unsigned i,unsigned session) {
  MotorSample s;
  const auto& motors=i<2?chassis.left_motors:chassis.right_motors;
  if(motors.size()!=2){s.connected=absent();return s;}
  const auto& motor=motors[i%2];s.signed_port=motor.get_port();
  const int port=std::abs(s.signed_port);s.requested=read_command(i,session);
  if(port<1 || port>21){s.connected=absent();return s;}
  const Value type=read([&]{return pros::c::registry_get_plugged_type(port-1);});
  s.connected={valid(type)?(type.n==static_cast<double>(pros::c::E_DEVICE_MOTOR)?1.0:0.0):NAN,type.error};
  if(s.connected.n!=1){s.rpm=s.mv=s.ma=s.encoder=s.power=s.torque=s.faults=s.flags=s.hot=absent();return s;}
  // Existing signed handles normalize movement telemetry; DO NOT negate RPM again.
  s.rpm=read([&]{return motor.get_actual_velocity();});
  s.mv=read([&]{return motor.get_voltage();});s.ma=read([&]{return motor.get_current_draw();});
  // Positive physical port: raw encoder counts, deliberately not labelled degrees.
  s.encoder=read([&]{return pros::c::motor_get_raw_position(port,&s.encoder_at);});
  s.power=read([&]{return motor.get_power();});s.torque=read([&]{return motor.get_torque();});
  s.faults=read([&]{return motor.get_faults();});s.flags=read([&]{return motor.get_flags();});
  s.hot=read([&]{return motor.is_over_temp();});return s;
}
unsigned io_errors=0,format_errors=0;
// Only the existing background task calls this formatter. No global serial-mode changes.
// Format the logical record first, reject truncation/non-ASCII, then emit whole tokens
// in bounded fragments. NUL terminators are never transmitted.
void line(const char* format,...) __attribute__((format(printf,1,2)));
void line(const char* format,...){
  char record[2048];
  va_list args;va_start(args,format);
  const int n=std::vsnprintf(record,sizeof(record),format,args);va_end(args);
  if(n<0 || static_cast<unsigned>(n)>=sizeof(record)){++format_errors;return;}
  for(int i=0;i<n;++i){const unsigned char c=record[i];
    if((c<32 && c!='\n') || c>126 || (c=='\n' && i!=n-1)){++format_errors;return;}}
  // Header keys are repeated on EVERY fragment, including slow records.
  char prefix[128]="EZ_DRIVE";std::size_t used=8;
  auto metadata=[](const char* t){return std::strncmp(t,"type=",5)==0 ||
      std::strncmp(t,"port=",5)==0 || std::strncmp(t,"seq=",4)==0 || std::strncmp(t,"session=",8)==0 || std::strncmp(t,"ms=",3)==0;};
  for(char* t=record;*t;){char* end=t+std::strcspn(t," \n");const char delimiter=*end;*end=0;
    if(metadata(t)){const auto len=std::strlen(t);if(used+1+len>=sizeof(prefix)){++format_errors;return;}
      prefix[used++]=' ';std::memcpy(prefix+used,t,len+1);used+=len;}
    *end=delimiter;if(!delimiter)break;t=end+1;
  }
  constexpr std::size_t capacity=192; // Includes newline and terminating NUL.
  char output[capacity];unsigned part=0;std::size_t length=0;
  auto start=[&]{const int k=std::snprintf(output,sizeof(output),"%s part=%u",prefix,++part);
    length=k<0?capacity:static_cast<std::size_t>(k);};
  auto emit=[&]{output[length++]='\n';output[length]=0;
    if(std::fwrite(output,1,length,stdout)!=length)++io_errors;};
  // Validate every token BEFORE emitting any fragment of this logical record.
  for(char* t=record;*t;){char* end=t+std::strcspn(t," \n");const char delimiter=*end;*end=0;
    if(!metadata(t) && std::strcmp(t,"EZ_DRIVE")!=0 && std::strlen(t)+used+24>=capacity){++format_errors;return;}
    *end=delimiter;if(!delimiter)break;t=end+1;
  }
  start();if(length>=capacity-2){++format_errors;return;}
  for(char* t=record;*t;){char* end=t+std::strcspn(t," \n");const char delimiter=*end;*end=0;
    if(*t && !metadata(t) && std::strcmp(t,"EZ_DRIVE")!=0){const auto len=std::strlen(t);
      if(length+1+len+2>capacity){emit();start();}
      output[length++]=' ';std::memcpy(output+length,t,len);length+=len;
    }
    *end=delimiter;if(!delimiter)break;t=end+1;
  }
  emit();
}
}

// A terminated/preempted observer cannot block ANY motor writer: try once, drop on
// contention. Reader never waits for a writer. No device read, printf or mutex here.
void ez::drive_motor_write_observe(Drive* drive,int port,int mv,int result,int error) noexcept {
  if(!drive_diagnostics::enabled || !active.load() || drive!=&chassis)return;
  unsigned i=0;while(i<4 && ports[i]!=std::abs(port))++i;
  if(i==4){observer_dropped.fetch_add(1);return;}
  auto& m=command[i];bool free=false;
  if(!m.busy.compare_exchange_strong(free,true)){observer_dropped.fetch_add(1);return;}
  m.seq.fetch_add(1);m.at.store(pros::millis());m.session.store(epoch.load());
  m.mv.store(mv);m.result.store(result);m.error.store(result==PROS_ERR?error:0);m.signed_port.store(port);
  m.seq.fetch_add(1);m.busy.store(false);
}

namespace drive_diagnostics {
void begin(){
  if(!enabled)return;
  active.store(false);epoch.fetch_add(1);inputs.seq.store(0);
  previous_loop=0;loop_ms=0;loop_period=0;loop_at=0;max_loop_ms=0;max_loop_period=0;
  active.store(true);
}
void end(){active.store(false);}
bool suppress_periodic(){return enabled && quiet_periodic && active.load();}
void input(int ly,int rx,int forward,int turn,int left,int right,bool coast){
  if(!enabled || !active.load())return;
  auto& m=inputs;m.seq.fetch_add(1);m.at=pros::millis();m.session=epoch.load();
  m.ly=ly;m.rx=rx;m.forward=forward;m.turn=turn;m.left=left;m.right=right;m.coast=coast;
  m.seq.fetch_add(1);
}
void loop_complete(unsigned start){
  if(!enabled || !active.load())return;
  const unsigned elapsed=pros::millis()-start,period=previous_loop?start-previous_loop:0;
  previous_loop=start;loop_ms=elapsed;loop_period=period;loop_at=pros::millis();
  max_loop_ms.store(std::max(elapsed,max_loop_ms.load()));max_loop_period.store(std::max(period,max_loop_period.load()));
  lift_state.store(static_cast<int>(lift_mode())); // Read in its existing owner task.
}
void background_update(){
  if(!enabled)return;
  // All remaining state belongs only to the existing display task.
  static unsigned session=0,last=0,last_slow=0,sequence=0,missed=0,previous_report_ms=0;
  static bool started=false,was_active=false,previous_valid=false;
  static ez::pose previous_pose{};static double previous_rotation=NAN;static unsigned previous_pose_at=0;
  const int saved_errno=errno;const unsigned now=pros::millis();
  const bool driving=active.load() && !pros::competition::is_disabled() && !pros::competition::is_autonomous();
  if(!driving){
    if(was_active)line("EZ_DRIVE type=STATE seq=%u ms=%u driver_enabled=0\n",sequence,now);
    was_active=false;previous_valid=false;errno=saved_errno;return;
  }
  const unsigned current_session=epoch.load();
  if(!started || current_session!=session){
    session=current_session;last=now-sample_ms;last_slow=now-slow_ms;sequence=missed=previous_report_ms=0;
    previous_valid=false;started=true;
    line("EZ_DRIVE type=CONFIG v=2 session=%u seq=0 ms=%u fast_ms=%u slow_ms=%u ports=-6/4/-3/2 wheel_diameter_config_in=%.3f ratio_live=%.6f cartridge_live_rpm=%.1f heading_hold=0 invalid=nan motor_encoder_units=raw_counts motor_velocity_units=shaft_rpm\n",
         session,now,sample_ms,slow_ms,configured_wheel_diameter_in,chassis.drive_ratio_get(),chassis.drive_rpm_get());
  }
  was_active=true;if(now-last<sample_ms){errno=saved_errno;return;}
  const unsigned dt=now-last;last=now;++sequence;missed+=dt/sample_ms-1;
  const bool slow=now-last_slow>=slow_ms;if(slow)last_slow=now;
  MotorSample motors[4];bool config_ok=true;
  for(unsigned i=0;i<4;++i){motors[i]=read_motor(i,session);config_ok&=motors[i].signed_port==expected_signed[i];}
  const Input in=read_input(session);
  const Value connected=read([]{return pros::c::controller_is_connected(pros::E_CONTROLLER_MASTER);});
  const Value heading=read([]{return pros::c::imu_get_heading(20);});
  const Value rotation=read([]{return pros::c::imu_get_rotation(20);});
  const Value imu_status=read([]{return pros::c::imu_get_status(20);});
  const bool imu_ok=valid(heading)&&valid(rotation)&&valid(imu_status)&&
      imu_status.n!=static_cast<double>(pros::E_IMU_STATUS_ERROR) && !(static_cast<unsigned>(imu_status.n)&pros::E_IMU_STATUS_CALIBRATING);
  const auto horizontal=nav_read_tracker(0),vertical=nav_read_tracker(1);
  const auto pose=nav_pose_get();const unsigned pose_at=pros::millis();
  const bool pose_ok=imu_ok && horizontal.valid && horizontal.error==0 && vertical.valid && vertical.error==0 &&
      chassis.odom_enabled() && std::isfinite(pose.x)&&std::isfinite(pose.y)&&std::isfinite(pose.theta);
  double odom_ips=NAN,yaw_dps=NAN;
  const unsigned pose_dt=pose_at-previous_pose_at;
  if(pose_ok && previous_valid && pose_dt>0 && pose_dt<=5*sample_ms){
    odom_ips=std::hypot(pose.x-previous_pose.x,pose.y-previous_pose.y)*1000.0/pose_dt;
    yaw_dps=(rotation.n-previous_rotation)*1000.0/pose_dt;
  }
  previous_pose=pose;previous_rotation=rotation.n;previous_pose_at=pose_at;previous_valid=pose_ok;
  const Value p16=read([]{return pros::c::rotation_get_position(mechanism_config::LIFT_ROTATION_PORT);});
  const double lift_deg=p16.n/100.0/mechanism_config::LIFT_SENSOR_DEG_PER_MECHANISM_DEG*mechanism_config::LIFT_P16_SOFTWARE_SIGN;
  const Value battery_mv=read([]{return pros::battery::get_voltage();}),battery_ma=read([]{return pros::battery::get_current();});
  const double left=(motors[0].rpm.n+motors[1].rpm.n)/2,right=(motors[2].rpm.n+motors[3].rpm.n)/2;
  const double mean=(left+right)/2,ratio=chassis.drive_ratio_get();
  const double wheel=config_ok&&std::isfinite(ratio)&&ratio>0?mean/ratio:NAN;
  const double ips=wheel*configured_wheel_diameter_in*3.14159265358979323846/60.0;
  const auto& c0=motors[0].requested;const auto& c1=motors[1].requested;
  const auto& c2=motors[2].requested;const auto& c3=motors[3].requested;
  const double lreq=config_ok&&c0.known&&c1.known&&c0.mv==c1.mv?c0.mv:NAN;
  const double rreq=config_ok&&c2.known&&c3.known&&c2.mv==c3.mv?c2.mv:NAN;
  const unsigned read_at=pros::millis(),read_ms=read_at-now;
  // One bounded printf per record, only from the background task. No printf from hooks.
  line("EZ_DRIVE type=INPUT seq=%u session=%u ms=%u input_ms=%.0f input_valid=%d raw_ly=%.0f raw_rx=%.0f forward=%.0f turn=%.0f mix_l=%.0f mix_r=%.0f L_req_mv=%.0f R_req_mv=%.0f controller=%.0f controller_errno=%d driver_enabled=1 coast=%.0f loop_body_ms=%u loop_period_ms=%u loop_at=%u max_body_ms=%u max_period_ms=%u\n",
       sequence,session,now,in.valid?static_cast<double>(in.at):NAN,in.valid,
       in.valid?static_cast<double>(in.ly):NAN,in.valid?static_cast<double>(in.rx):NAN,
       in.valid?static_cast<double>(in.forward):NAN,in.valid?static_cast<double>(in.turn):NAN,
       in.valid?static_cast<double>(in.left):NAN,in.valid?static_cast<double>(in.right):NAN,lreq,rreq,
       connected.n,connected.error,in.valid?static_cast<double>(in.coast):NAN,
       loop_ms.load(),loop_period.load(),loop_at.load(),max_loop_ms.load(),max_loop_period.load());
  for(unsigned i=0;i<4;++i){
    const auto& m=motors[i];const auto& c=m.requested;const bool known=c.known&&c.signed_port==m.signed_port;
    line("EZ_DRIVE type=MOTOR seq=%u ms=%u port=%d signed_port=%d connected=%.0f cmd_ms=%.0f cmd_age_ms=%.0f req_mv=%.0f req_electrical_mv=%.0f write_result=%.0f write_errno=%d rpm=%.3f reported_mv=%.0f current_ma=%.0f encoder_counts=%.0f encoder_ms=%u power_w=%.3f torque_nm=%.4f faults=%.0f flags=%.0f overtemp=%.0f err=%d/%d/%d/%d/%d/%d/%d/%d/%d/%d\n",
      sequence,now,ports[i],m.signed_port,m.connected.n,known?static_cast<double>(c.at):NAN,
      known?static_cast<double>(read_at-c.at):NAN,known?static_cast<double>(c.mv):NAN,
      known?static_cast<double>(c.mv*(c.signed_port<0?-1:1)):NAN,known?static_cast<double>(c.result):NAN,known?c.error:ENODATA,
      m.rpm.n,m.mv.n,m.ma.n,m.encoder.n,static_cast<unsigned>(m.encoder_at),m.power.n,m.torque.n,m.faults.n,m.flags.n,m.hot.n,
      m.connected.error,m.rpm.error,m.mv.error,m.ma.error,m.encoder.error,m.power.error,m.torque.error,m.faults.error,m.flags.error,m.hot.error);
  }
  line("EZ_DRIVE type=PERF seq=%u ms=%u dt_ms=%u read_span_ms=%u prev_report_ms=%u missed_intervals=%u observer_drops=%u io_errors=%u format_errors=%u config_ok=%d L_rpm=%.3f R_rpm=%.3f L_diff_rpm=%.3f R_diff_rpm=%.3f mean_rpm=%.3f wheel_rpm_est=%.3f encoder_ips_est=%.3f odom_ips=%.3f yaw_dps=%.3f x=%.3f y=%.3f heading=%.3f imu_heading=%.3f pose_ok=%d imu_status=%.0f p5_cd=%.0f p7_cd=%.0f p16_deg=%.3f lift_mode=%d output_fault=%d nav_fault_history=%d battery_mv=%.0f battery_ma=%.0f err=%d/%d/%d/%d/%d/%d/%d/%d\n",
    sequence,now,dt,read_ms,previous_report_ms,missed,observer_dropped.load(),io_errors,format_errors,config_ok,
    left,right,motors[0].rpm.n-motors[1].rpm.n,motors[2].rpm.n-motors[3].rpm.n,mean,wheel,ips,odom_ips,yaw_dps,
    pose.x,pose.y,pose.theta,heading.n,pose_ok,imu_status.n,horizontal.raw_cd,vertical.raw_cd,lift_deg,lift_state.load(),
    static_cast<int>(ez::motion_output_fault_get()),nav_sensor_fault_latched(),battery_mv.n,battery_ma.n,
    heading.error,rotation.error,imu_status.error,horizontal.error,vertical.error,p16.error,battery_mv.error,battery_ma.error);
  if(slow){
    for(unsigned i=0;i<4;++i){
      const auto& list=i<2?chassis.left_motors:chassis.right_motors;
      Value temp=absent(),gear=absent(),brake=absent(),limit=absent(),vlimit=absent();
      if(list.size()==2 && motors[i].connected.n==1){const auto& m=list[i%2];
        temp=read([&]{return m.get_temperature();});gear=read([&]{return m.get_gearing();});brake=read([&]{return m.get_brake_mode();});
        limit=read([&]{return m.get_current_limit();});vlimit=read([&]{return m.get_voltage_limit();});}
      line("EZ_DRIVE type=HEALTH seq=%u ms=%u port=%d temperature_c=%.2f gear_enum=%.0f brake_enum=%.0f current_limit_ma=%.0f voltage_limit_mv=%.0f err=%d/%d/%d/%d/%d\n",
          sequence,now,ports[i],temp.n,gear.n,brake.n,limit.n,vlimit.n,temp.error,gear.error,brake.error,limit.error,vlimit.error);
    }
    const Value cap=read([]{return pros::battery::get_capacity();}),temp=read([]{return pros::battery::get_temperature();});
    line("EZ_DRIVE type=BATTERY seq=%u ms=%u capacity_pct=%.2f temperature_c=%.2f err=%d/%d\n",sequence,now,cap.n,temp.n,cap.error,temp.error);
  }
  previous_report_ms=pros::millis()-now;errno=saved_errno;
}
}
