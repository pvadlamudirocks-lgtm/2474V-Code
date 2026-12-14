#include <atomic>
#include <cassert>
#include <cmath>
#include <cerrno>
#include <climits>
#include <iostream>
#include <limits>
#include "odometry_requirements.hpp"
constexpr int PROS_ERR=INT_MAX;
enum class Owner {none,autonomous};inline std::atomic<Owner> owner{Owner::none};
std::atomic<bool> odom_started{true},drive_feedback_ready{true},odom_ready{true};
std::atomic<const char*> odom_failure{"none"};std::atomic<int> odom_failure_port{0};
namespace sim {inline bool p5=false,p7=true,imu=true,encoders=true,uses5=false;inline unsigned p5_reads=0;}
namespace telemetry {template<class... A>int printf(const char*,A...){return 0;}}
namespace commissioning {inline bool imu_status_ready(unsigned s){return s==0;}}
namespace pros {
enum class MotorUnits {rotations};enum class MotorGears {blue};void delay(unsigned){}
namespace c {
int imu_get_status(int){return sim::imu?0:PROS_ERR;}
int rotation_get_position(int p){if(p==5){++sim::p5_reads;return sim::p5?0:PROS_ERR;}return sim::p7?0:PROS_ERR;}
}
}
namespace robot_config::drive {inline int left_ports[]={-6,4},right_ports[]={-3,2};}
namespace hw {
struct Group {
 bool left=false;
 int get_port(unsigned i){return left?robot_config::drive::left_ports[i]:robot_config::drive::right_ports[i];}
 pros::MotorGears get_gearing(unsigned){return pros::MotorGears::blue;}
 pros::MotorUnits get_encoder_units(unsigned){return pros::MotorUnits::rotations;}
 double get_position(unsigned){return sim::encoders?0:std::numeric_limits<double>::quiet_NaN();}
};
Group left{true},right{false};
struct Imu {double get_rotation(){return sim::imu?0:std::numeric_limits<double>::quiet_NaN();}} imu;
bool horizontal_tracking_required(){return sim::uses5;}
}
struct Chassis {struct Pose {double x=0,y=0,theta=0;};Pose getPose(){return {};}} chassis;
#include "sensors.hpp"
void reset(){odom_ready=true;sim::p5=false;sim::p7=true;sim::imu=true;sim::encoders=true;sim::uses5=false;sim::p5_reads=0;errno=0;}
int main(){
 for(auto mode:{Owner::none,Owner::autonomous}){
  owner=mode;reset();assert(validate_sensors(false)&&odom_ready&&sim::p5_reads==0);
  reset();sim::uses5=true;assert(!validate_sensors(false)&&!odom_ready&&sim::p5_reads>0);assert(odom_failure_port==5);
  reset();sim::uses5=true;sim::p5=true;assert(validate_sensors(false));
  reset();sim::p7=false;assert(!validate_sensors(false)&&!odom_ready);assert(odom_failure_port==7);
  reset();sim::imu=false;assert(!validate_sensors(false)&&!odom_ready);assert(odom_failure_port==20);
  reset();sim::encoders=false;assert(!validate_sensors(false)&&!odom_ready);
 }
 std::cout<<"PASS actual sensor-health function idle/active: optional P5 absent accepted without reads, wired P5 required, P7/IMU/encoders remain mandatory\n";
}
