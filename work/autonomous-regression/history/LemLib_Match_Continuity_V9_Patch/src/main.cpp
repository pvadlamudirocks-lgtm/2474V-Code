#include "continuity.hpp"
#include "telemetry_queue.hpp"
#include "main.h"
#include "robot_runtime.hpp"
#include "autons.hpp"
#include <atomic>
#include <cstring>
#include <cstdio>
namespace autons {bool scoring_calibration_mode();}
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
    // Keep the completed calibration across the disabled interval; never reset pose.
    bool timed_calibration_attempted=false;
    bool timed_calibration_complete=false;
    for(;;){
        const unsigned next=request.load();
        if(next!=seen){
            seen=next;
            switch(static_cast<Mode>(next&3u)){
                case Mode::autonomous:
                    if(!pros::competition::is_disabled()&&pros::competition::is_autonomous()){
                        if(!robot::prepare_new_autonomous_period()){
                            telemetry::printf("AUTON ENTRY BLOCK: previous fault not safely cleared: %s\n",robot::stop_reason());
                            break;
                        }
                        if(autons::scoring_calibration_mode()){
                            timed_calibration_attempted=true;
                            timed_calibration_complete=false;
                            telemetry::printf("CALIBRATION TIMED RUN: unloaded practice; autonomous approach starts now\n");
                            autons::run_selected();
                            timed_calibration_complete=std::strcmp(robot::stop_reason(),"pinnacle commands complete")==0;
                            if(timed_calibration_complete)
                                telemetry::printf("CALIBRATION WAIT DRIVER: keep sticks neutral; wait for driver period and ROUTE START; do not restart\n");
                            else telemetry::printf("CALIBRATION TIMED RUN FAILED: %s\n",robot::stop_reason());
                        }else autons::run_selected();
                    }
                    break;
                case Mode::driver:
                    if(!pros::competition::is_disabled()&&!pros::competition::is_autonomous()){
                        if(autons::scoring_calibration_mode()&&timed_calibration_attempted){
                            if(timed_calibration_complete){
                                telemetry::printf("CALIBRATION HANDOFF: neutral sticks; wait ROUTE START, then R2 before/after correction\n");
                                robot::run_driver();
                            }else {
                                telemetry::printf("CALIBRATION WARNING: timed calibration did not complete; normal driver entry, route sample not qualified\n");
                                robot::run_driver();
                            }
                        }else {
                            telemetry::printf("NORMAL DRIVER START: no calibration trigger required\n");
                            robot::run_driver();
                        }
                    }
                    break;
                case Mode::disabled:robot::disable_robot();break;
            }
        }
        pros::delay(5);
    }
}
}
void initialize(){
    robot::initialize_robot();
    if(autons::passive_offset_mode()){
        // No competition service, so neither driver nor auton acquires outputs.
        if(std::strcmp(robot::stop_reason(),"ready")==0&&robot::sensors_healthy())autons::start_passive_offset_recorder();
        else telemetry::printf("PASSIVE BLOCK: startup not ready\n");
        return;
    }
    static pros::Task service(competition_service,nullptr,"competition service");if(!static_cast<pros::task_t>(service)){robot::continuity::ledger.note(robot::continuity::Code::task_competition,pros::millis(),robot::continuity::Effect::global);robot::disable_robot();}
}
void competition_initialize(){}
void disabled(){post(Mode::disabled);}
void autonomous(){post(Mode::autonomous);while(!pros::competition::is_disabled()&&pros::competition::is_autonomous())pros::delay(20);}
void opcontrol(){post(Mode::driver);while(!pros::competition::is_disabled()&&!pros::competition::is_autonomous())pros::delay(20);}

