#include "runtime_fixture.hpp"
namespace r{struct MotorSpec{int port;int cartridge;bool native_reversed;};inline MotorSpec lift_top{13,1,false},lift_left{14,1,false},lift_right{15,1,false},toggle{19,1,true};inline int lift_rotation_port=16;}
namespace pros {struct Motor:MotorGroup{int port;explicit Motor(int p):port(p){}int get_port(){return port;}int get_gearing(){return 1;}};}
namespace pros::c{enum v5_device_e_t{E_DEVICE_MOTOR=2,E_DEVICE_ROTATION=4};v5_device_e_t get_plugged_type(std::uint8_t p){return p==16?E_DEVICE_ROTATION:E_DEVICE_MOTOR;}}
using Mode=robot::mechanisms::Mode;namespace motor_health=robot::motor_health;namespace continuity=robot::continuity;
inline bool health_read_error=false;
struct Sensor{int get_port(){return 16;}};
struct Adapter{pros::Motor top_{13},left_{14},right_{15},toggle_{-19};Sensor sensor_;bool healthy();Mode mode(){return pros::autonomous?Mode::autonomous:Mode::driver;}bool write_lift(int){bool a=top_.move_voltage(0)==1,b=left_.move_voltage(0)==1,c=right_.move_voltage(0)==1;return a&&b&&c;}bool write_toggle(int){return toggle_.move_voltage(0)==1;}};
#include "adapter_under_test.hpp"
int main(){reset();Adapter a;pros::c::transient_reads=1;assert(a.healthy()&&pros::clock==1010&&a.top_.zeros&&a.left_.zeros&&a.right_.zeros&&a.toggle_.zeros);assert(!a.top_.nonzero&&!a.toggle_.nonzero);
 reset();Adapter b;pros::c::read_error=true;assert(!b.healthy()&&pros::clock==1020&&b.top_.zeros==3&&b.toggle_.zeros==3);
 reset();Adapter c;pros::autonomous=true;pros::c::read_error=true;assert(!c.healthy()&&pros::clock==1000);
 for(int p:{13,14,15,19})for(unsigned f:{2u,6u}){reset();Adapter d;pros::c::faults[p]=f;assert(!d.healthy()&&motor_health::active(p)&&pros::clock==1000);pros::c::faults[p]=0;assert(d.healthy()&&!motor_health::active(p));}
 reset();Adapter e;pros::c::transient_reads=1;e.top_.fail_zero=true;assert(!e.healthy());
 std::puts("PASS actual mechanism adapter: transient stop/fresh-read recovery, persistent errors, failed zero, all mechanism electrical faults2/6 and no autonomous read-retry continuation");
}