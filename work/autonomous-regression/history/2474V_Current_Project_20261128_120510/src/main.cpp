#include "main.h"
#include "robot_runtime.hpp"
#include "autons.hpp"
#include <atomic>
namespace {
// PROS may delete its competition callback task during a mode change. Keep
// mutex-owning driver and autonomous work in one persistent service instead.
// The standard callbacks publish the requested mode; hardware checks still use
// actual competition state on every drive write.
enum class Mode : unsigned {disabled=0,autonomous=1,driver=2};
std::atomic<unsigned> request{0};
void post(Mode mode){
    unsigned old=request.load();
    while(!request.compare_exchange_weak(old,((old+4u)&~3u)|static_cast<unsigned>(mode))){}
}
void competition_service(void*){
    unsigned seen=0;
    for(;;){
        const unsigned next=request.load();
        if(next!=seen){
            seen=next;
            switch(static_cast<Mode>(next&3u)){
                case Mode::autonomous:if(!pros::competition::is_disabled()&&pros::competition::is_autonomous())autons::run_selected();break;
                case Mode::driver:if(!pros::competition::is_disabled()&&!pros::competition::is_autonomous())robot::run_driver();break;
                case Mode::disabled:robot::disable_robot();break;
            }
        }
        pros::delay(5);
    }
}
}
void initialize(){robot::initialize_robot();static pros::Task service(competition_service,nullptr,"competition service");(void)service;}
void competition_initialize(){}
void disabled(){post(Mode::disabled);}
void autonomous(){post(Mode::autonomous);while(!pros::competition::is_disabled()&&pros::competition::is_autonomous())pros::delay(20);}
void opcontrol(){post(Mode::driver);while(!pros::competition::is_disabled()&&!pros::competition::is_autonomous())pros::delay(20);}

