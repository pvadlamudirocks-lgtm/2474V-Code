#include "continuity.hpp"
#include "match_profile.hpp"
#include "chassis.hpp"
#include <cerrno>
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
std::atomic<unsigned> auton_callbacks{0}, last_auton_status{256};
void post(Mode mode,bool from_callback=true){
    if(mode==Mode::autonomous&&from_callback){last_auton_status=pros::competition::get_status();++auton_callbacks;}
    unsigned old=request.load();
    while(!request.compare_exchange_weak(old,((old+4u)&~3u)|static_cast<unsigned>(mode))){}
}
// MATCH_PROFILE_V1
void selectMatchProfile(){
    telemetry::printf(
        "SELECT MODE: connect competition switch OR hold Y for Driver Skills\n");

    unsigned held=0;

    for(;;){
        if(pros::competition::is_connected()){
            match_profile::selected=match_profile::Mode::competition;
            telemetry::printf("PROFILE COMPETITION SELECTED\n");
            return;
        }

        errno=0;
        const int y=hw::controller.get_digital(
            pros::E_CONTROLLER_DIGITAL_Y);
        const bool valid=!errno;

        const bool allowed=
            !pros::competition::is_disabled() &&
            !pros::competition::is_autonomous() &&
            robot::health_recovery_neutral();

        if(valid && y==1 && allowed){
            held+=20;
            if(held>=800){
                telemetry::printf("DRIVER SKILLS SELECTED: release Y\n");

                while(!pros::competition::is_connected() &&
                      !pros::competition::is_disabled()){
                    errno=0;
                    const int released=hw::controller.get_digital(
                        pros::E_CONTROLLER_DIGITAL_Y);

                    if(!errno && released==0 &&
                       robot::health_recovery_neutral() &&
                       !pros::competition::is_autonomous()){
                        match_profile::selected=match_profile::Mode::skills;
                        return;
                    }
                    pros::delay(20);
                }

                held=0;
            }
        }else held=0;

        pros::delay(20);
    }
}

void competition_service(void*){
    selectMatchProfile();

    if(match_profile::selected.load()==match_profile::Mode::skills){
        telemetry::printf("PROFILE DRIVER SKILLS ACTIVE\n");
        robot::run_driver();
        match_profile::selected=match_profile::Mode::locked;
        robot::disable_robot();
        telemetry::printf("DRIVER SKILLS ENDED: restart program to select mode\n");
        for(;;)pros::delay(20);
    }
    unsigned seen=0, reported=0, reported_status=256;
    // Keep the completed calibration across the disabled interval; never reset pose.
    bool auton_serviced=false;
    bool timed_calibration_attempted=false;
    bool timed_calibration_complete=false;
    for(;;){
        // Callback-independent detection of a real enabled autonomous period.
        // Do not synthesize autonomous from a driver or disabled state.
        const bool live_auton=pros::competition::is_autonomous();
        const bool live_disabled=pros::competition::is_disabled();
        if(live_disabled||!live_auton)auton_serviced=false; // a disabled interval ends the enabled autonomous period
        const unsigned pending=request.load();
        if(live_auton&&!live_disabled&&!auton_serviced &&
           (pending==seen||static_cast<Mode>(pending&3u)!=Mode::autonomous)){
            telemetry::printf("MODE LIVE AUTON: callback fallback ms=%u status=%u\n",(unsigned)pros::millis(),(unsigned)pros::competition::get_status());
            post(Mode::autonomous,false);
        }
        const unsigned next=request.load();
        if(next!=seen){
            const Mode mode=static_cast<Mode>(next&3u);
            const unsigned status=pros::competition::get_status();
            const bool disabled=pros::competition::is_disabled();
            const bool autonomous=pros::competition::is_autonomous();
            const bool matches=mode==Mode::disabled || (!disabled &&
                ((mode==Mode::autonomous && autonomous)||(mode==Mode::driver && match_profile::driverAllowed())));
                
            if(next!=reported||status!=reported_status){
                reported=next;reported_status=status;
                telemetry::printf("MODE REQUEST ms=%u seq=%u requested=%u status=%u disabled=%d auton=%d connected=%d field=%d switch=%d match=%d auton_callbacks=%u last_auton_status=%u\n",
                    (unsigned)pros::millis(),next>>2,(unsigned)mode,status,(int)disabled,(int)autonomous,
                    (int)pros::competition::is_connected(),(int)pros::competition::is_field_control(),(int)pros::competition::is_competition_switch(),(int)matches,auton_callbacks.load(),last_auton_status.load());
            }
            // Keep an unmatched request pending. A newer callback supersedes it.
            // Disabled requests always revoke outputs; never emulate autonomous in driver.
            if(!matches||request.load()!=next){pros::delay(5);continue;}
            switch(mode){
                case Mode::autonomous:
                    if(!pros::competition::is_disabled()&&pros::competition::is_autonomous()){
                        seen=next;
                        if(auton_serviced)break;
                        auton_serviced=true;
                        telemetry::begin_auton_capture();
                        telemetry::printf("MODE DISPATCH AUTON ms=%u\n",(unsigned)pros::millis());
                        if(!robot::prepare_new_autonomous_period()){
                            telemetry::printf("AUTON ENTRY BLOCK: previous fault not safely cleared: %s\n",robot::stop_reason());
                            telemetry::end_auton_capture();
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
                        telemetry::printf("MODE AUTON RETURN ms=%u status=%u reason=%s\n",(unsigned)pros::millis(),(unsigned)pros::competition::get_status(),robot::stop_reason());
                        telemetry::end_auton_capture();
                    }
                    break;
                case Mode::driver:
                    if(!pros::competition::is_disabled()&&!pros::competition::is_autonomous()){
                        seen=next;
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
                case Mode::disabled:seen=next;robot::disable_robot();break;
            }
        }
        pros::delay(5);
    }
}
}
void initialize(){
    robot::initialize_robot();
    telemetry::printf("AUTON EXEC V2: status=%u; live autonomous required; disabled ends period; school field/no-homing entry\n",(unsigned)pros::competition::get_status());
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

