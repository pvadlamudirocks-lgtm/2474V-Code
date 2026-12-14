#include "competition_session.hpp"
#include "pros/misc.hpp"
#include <atomic>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
constexpr int PROS_ERR=std::numeric_limits<int>::max();
namespace test {inline unsigned writes=0,zeros=0,cancels=0,joins=0;inline bool stop=false,danger=false,write_error=false;}
namespace pros {
struct MotorGroup{
 int move(int)const{++test::writes;return test::write_error?PROS_ERR:1;}
 int move_voltage(int)const{++test::writes;return test::write_error?PROS_ERR:1;}
};
}
class DriveMotors:public pros::MotorGroup{public:int move(int)const;int move_voltage(int)const;};
namespace hw {inline DriveMotors left,right;}
enum class Owner{none,driver,autonomous};
std::atomic<Owner> owner{Owner::none};std::atomic<bool> faulted{false};
inline int output_mutex=0;inline bool low_power=false;inline std::atomic<int> left_command{0},right_command{0};inline const char* reason="";
struct Lock{explicit Lock(int&){}explicit operator bool()const{return true;}};
void lock_timeout(const char*){assert(false);}
namespace robot::motor_health {
bool drive_fault_active(){return test::danger;}
template<class... A>void command(A...){ }
}
bool raw_zero(){++test::zeros;return true;}
bool auton_mode(){return robot::competition::active()&&robot::competition::allowed(sim::clock);}
bool emergency_clear(){return !test::stop;}
bool low_power_expired(){return false;}
// These definitions are extracted byte-for-byte from actual runtime functions.
#include "writers_under_test.hpp"
inline std::atomic<bool> odom_started{true};
struct MockPose{double theta=0;};struct MockTurnParams{int maxSpeed=0;};
struct MockChassis {
 void cancelAllMotions(){assert(owner==Owner::none);++test::cancels;}
 MockPose getPose(){return {};}
 void turnToHeading(double,int,MockTurnParams,bool async){
  assert(!async&&owner==Owner::none);++test::joins;
  const auto before=test::writes;assert(hw::left.move(20)==PROS_ERR);assert(test::writes==before);
 }
}chassis;
#include "drain_under_test.hpp"
void start(robot::competition::Profile profile,bool field){
 robot::competition::end();sim::mode={true,!field,field,false,true};robot::competition::observeMode(sim::mode,0);
 sim::mode.autonomous=true;sim::mode.disabled=false;sim::clock=100;robot::competition::observeMode(sim::mode,100);
 assert(robot::competition::begin(profile,100));owner=Owner::autonomous;faulted=false;test::stop=test::danger=test::write_error=false;
}
int main(){using robot::competition::Profile;
 for(bool field:{false,true}){
  start(Profile::match_preload,field);assert(hw::left.move(25)==1&&hw::right.move_voltage(2000)==1);
  auto n=test::writes;test::stop=true;assert(hw::left.move(25)==PROS_ERR&&test::writes==n);test::stop=false;
  sim::mode.disabled=true;assert(hw::left.move(25)==PROS_ERR&&test::writes==n);sim::mode.disabled=false;
  owner=Owner::driver;assert(hw::left.move(0)==PROS_ERR&&hw::left.move(25)==PROS_ERR&&test::writes==n);
  owner=Owner::autonomous;sim::clock=14750;assert(hw::left.move(25)==PROS_ERR&&test::writes==n);
  owner=Owner::none;drain_native();assert(test::writes==n);
 }
 start(Profile::match_preload,false);sim::mode=robot::competition::decodeStatus(2);
 assert(hw::left.move(25)==1); // built-in Timed Run need not identify a switch
 start(Profile::development_one_stack,false);sim::clock=59749;assert(hw::left.move(25)==1);
 auto n=test::writes;sim::clock=59750;assert(hw::left.move(25)==PROS_ERR&&test::writes==n);
 start(Profile::match_preload,false);test::danger=true;assert(hw::left.move(25)==PROS_ERR&&owner==Owner::none&&faulted);
 start(Profile::match_preload,false);test::write_error=true;assert(hw::right.move(25)==PROS_ERR&&owner==Owner::none&&faulted);
 assert(test::cancels==2&&test::joins==2&&test::zeros>=2);
 robot::competition::end();
 std::cout<<"PASS actual native writers/drain: switch+field, A, disable, deadline, stale driver writes, health, write failure, revoked synchronous drain\n";
}
