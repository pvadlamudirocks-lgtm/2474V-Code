#include "driver_pros_adapter.hpp"
#include "pros/rtos.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
using namespace robot::driver;
unsigned checks=0;
void require(bool v,const char* m){++checks;if(!v){std::cerr<<"FAIL: "<<m<<'\n';std::exit(1);}}
int main(){
    pros::MotorGroup l({-6,4}),r({-3,2});pros::Controller c;std::uint32_t epoch=1;
    ProsHardware a(l,r,c,epoch);
    l.positions={300,9999};r.positions={1,-9999};r.units[0]=pros::MotorUnits::rotations;
    auto p=normalize(a.read_feedback(),pros::millis());
    require(p && std::abs(p->left-p->right)<1e-9,"first motor only, signed feedback, asymmetric units");
    require(a.read_feedback().epoch==1,"epoch propagated");++epoch;require(a.read_feedback().epoch==2,"external origin epoch");
    l.fail_read=true;require(!a.read_feedback().valid,"motor read failure");l.fail_read=false;
    r.gears[1]=pros::MotorGears::green;require(!a.read_feedback().valid,"second motor incorrect gearing");r.gears[1]=pros::MotorGears::blue;
    l.ports[0]=6;require(!a.read_feedback().valid,"signed port mismatch");l.ports[0]=-6;
    c.connected=0;require(!a.read_input(),"controller disconnected");c.connected=1;
    c.y=128;require(!a.read_input(),"invalid input");c.y=50;c.x=-10;c.up=1;
    auto i=a.read_input();require(i && i->y==50&&i->x==-10&&i->up_edge,"controller mapping");
    require(a.set_brake(Brake::brake),"both sides BRAKE");require(l.brakes.back()==pros::MotorBrake::brake&&r.brakes.back()==pros::MotorBrake::brake,"brake mapping");
    require(a.write_mv({1000,-2000}),"normal write");require(l.writes.back()==1000&&r.writes.back()==-2000,"no extra reversal");
    require(!a.write_mv({12001,0})&&l.writes.back()==0&&r.writes.back()==0,"out of range zero");
    r.fail_nonzero=true;require(!a.write_mv({1000,1000})&&l.writes.back()==0&&r.writes.back()==0,"partial write zero retry");r.fail_nonzero=false;
    l.disable_after_write=true;auto n=r.writes.size();require(!a.write_mv({1000,1000}),"disable between side writes");require(r.writes.size()==n+1&&r.writes.back()==0&&l.writes.back()==0,"right never receives nonzero after observed disable");l.disable_after_write=false;
    require(!a.set_brake(Brake::coast),"no coast transition while disabled");require(a.write_mv({0,0}),"explicit zero while disabled");
    pros::competition::disabled=false;pros::clock_ms=1499;require(!a.write_mv({10,10}),"startup inhibit");pros::clock_ms=2000;
    r.fail_zero=true;require(!a.write_mv({0,0}),"failed zero reported");
    std::cout<<"PASS: "<<checks<<" adapter assertions with simulated PROS API (not firmware validation)\n";
}
