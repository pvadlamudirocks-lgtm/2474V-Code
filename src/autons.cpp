#include "autons.hpp"
#include "chassis.hpp"
#include "robot_runtime.hpp"
#include "motion_log.hpp"
#include <cstdio>
#include <cmath>
#include <cerrno>
#include "pros/motors.h"
#include "pros/rotation.h"

namespace autons {
// SELECT A TEST HERE. Ordinary pros make; no commissioning build flags.
enum class Test { straight24, straight48, short_move, reverse24, turn90, turn_minus90,
                  turn180, small_turn, wraparound, diagonal, boomerang, reverse_boomerang,
                  swing, chaining, return_to_origin, low_power_short, pinnacle, lift_timing, powered_diagnostics };


constexpr Test selected = Test::pinnacle;

// ============================================================================
// PINNACLE AUTONOMOUS — EDIT HERE (V8 WORKING BASELINE, READABLE ROUTE)
// ============================================================================
// Frame: start (0,0,0); +Y forward, +X right, heading clockwise from +Y.
// Point: { x, y, timeout_ms, max_speed }
// Turn:  { hpros terminal | Tee-Object -FilePath "$HOME\Downloads\Pinnacle_V8_Readable_Route.txt"eading, timeout_ms, max_speed }
// Speeds are motor command limits (1..127), not RPM.
// All coordinates below are the measured V8 route, not new tuning.
void pinnacle() {
    constexpr robot::PinnacleRoute route{
        // 1. Close claw, reset local pose, drive clear of pins.
        .clearance_drive = { 0.021f, 20.308f, 3500, 65 },

        // 2. Turn toward the alliance goal approach.
        .initial_turn = { 298.38f, 2200, 55 },

        // 3. Drive to the lift staging position.
        .transit_drive = { -18.874f, 17.003f, 3500, 65 },

        // 4. Align at the safe lift staging pose.
        .lift_alignment = { 213.55f, 2200, 55 },

        // 5. Raise lift and wait for verified clearance.
        .lift_clearance_deg = 361.67,

        // 6. Turn toward the goal, with lift raised.
        .goal_alignment = { 253.21f, 1800, 55 },

        // 7. Final approach (includes the existing 1.5-inch setback).
        .scoring_drive = { -26.130f, 15.432f, 2500, 40 },

        // 8. Runtime lowers to home (0 deg), settles, waits 200 ms,
        //    checks position and lift, then opens the claw.
    };

    // The runtime executes the recipe above and owns all safety checks.
    robot::run_pinnacle(route);
}
// ============================================================================
// Other autonomous/diagnostic tests below. Edit only when intentionally testing.
// ============================================================================
constexpr bool supervised_low_power_acknowledged = false;
// EDIT THE FIRST TUNING TEST HERE. All normal tests require healthy hardware.
constexpr float straight24_speed = 50;
constexpr int straight24_timeout_ms = 5000;

using motion_log::Check;

void straight24() {
    constexpr float x=0, y=24;
    motion_log::begin("straight24",x,y,0,straight24_timeout_ms,Check::pose);
    chassis.moveToPoint(x,y,straight24_timeout_ms,{.maxSpeed=straight24_speed});
}
void straight48() {
    constexpr float x=0,y=48; constexpr int timeout=6000;
    motion_log::begin("straight48",x,y,0,timeout,Check::pose);
    chassis.moveToPoint(x,y,timeout,{.maxSpeed=70});
}
void short_move() {
    constexpr float x=0,y=6; constexpr int timeout=2500;
    motion_log::begin("short6",x,y,0,timeout,Check::pose);
    chassis.moveToPoint(x,y,timeout,{.maxSpeed=40});
}
void reverse24() {
    constexpr float x=0,y=-24; constexpr int timeout=5000;
    motion_log::begin("reverse24",x,y,0,timeout,Check::pose);
    chassis.moveToPoint(x,y,timeout,{.forwards=false,.maxSpeed=50});
}
void turn90() {
    constexpr float h=90; constexpr int timeout=2500;
    motion_log::begin("turn90",0,0,h,timeout,Check::heading);
    chassis.turnToHeading(h,timeout,{.maxSpeed=50});
}
void turn_minus90() {
    constexpr float h=-90; constexpr int timeout=2500;
    motion_log::begin("turn-90",0,0,h,timeout,Check::heading);
    chassis.turnToHeading(h,timeout,{.maxSpeed=50});
}
void turn180() {
    constexpr float h=180; constexpr int timeout=3500;
    motion_log::begin("turn180",0,0,h,timeout,Check::heading);
    chassis.turnToHeading(h,timeout,{.maxSpeed=50});
}
void small_turn() {
    constexpr float h=15; constexpr int timeout=2000;
    motion_log::begin("turn15",0,0,h,timeout,Check::heading);
    chassis.turnToHeading(h,timeout,{.maxSpeed=40});
}
void wraparound() {
    constexpr float h=10; constexpr int timeout=2500;
    chassis.setPose(0,0,350);
    motion_log::begin("wrap350to10",0,0,h,timeout,Check::heading);
    chassis.turnToHeading(h,timeout,{.maxSpeed=40});
}
void diagonal() {
    constexpr float x=12,y=24; constexpr int timeout=5000;
    motion_log::begin("diagonal",x,y,0,timeout,Check::position);
    chassis.moveToPoint(x,y,timeout,{.maxSpeed=50});
}
void boomerang() {
    constexpr float x=12,y=24,h=45; constexpr int timeout=5000;
    motion_log::begin("boomerang",x,y,h,timeout,Check::pose);
    chassis.moveToPose(x,y,h,timeout,{
    .horizontalDrift=8,
    .lead=.6f,
    .maxSpeed=50

});
}


void reverse_boomerang() {
    constexpr float x=-12,y=-24,h=45;
    constexpr int timeout=5000;

    motion_log::begin("reverse_boomerang",x,y,h,timeout,Check::pose);

    chassis.moveToPose(x,y,h,timeout,{
        .forwards=false,
        .horizontalDrift=8,
        .lead=.6f,
        .maxSpeed=50
    });
}

void swing() {
    constexpr float h=90; constexpr int timeout=3000;
    motion_log::begin("swing90",0,0,h,timeout,Check::heading);
    chassis.swingToHeading(h,lemlib::DriveSide::LEFT,timeout,{.maxSpeed=40});
}


void chaining() {
    constexpr int first=4000, second=4000;

    motion_log::begin(
        "boomerang_chain",
        24,48,0,
        first+second,
        Check::pose
    );

    chassis.moveToPose(12,24,45,first,{
        .horizontalDrift=8,
        .lead=.6f,
        .maxSpeed=50,
        .minSpeed=35,
        .earlyExitRange=3
    });

    chassis.moveToPose(24,48,0,second,{
    .horizontalDrift=8,
    .lead=.45f,
    .maxSpeed=50
});

}

void return_to_origin() {
    constexpr int first=5000,second=5000;
    motion_log::begin("return_to_origin",0,0,0,first+second,Check::pose);
    chassis.moveToPoint(0,24,first,{.maxSpeed=50});
    chassis.moveToPoint(0,0,second,{.forwards=false,.maxSpeed=50});
}
void low_power_short() {
    constexpr float y=6; constexpr int timeout=4000;
    motion_log::begin("supervised_short6",0,y,0,timeout,Check::pose);
    chassis.moveToPoint(0,y,timeout,{.maxSpeed=30});
}

// Temporary powered diagnostic selection. Restore Test::pinnacle to run scoring again.
// Uses the existing ownership, current, temperature, A and disable checks.
void powered_diagnostics() {
    std::printf("LATERAL TRIAL V1: candidate kP=24 kI=0.2 kD=12; forward24, reverse_to_origin; lift home, empty field\n");
    if (!robot::begin_autonomous(false)) {
        std::printf("DIAG BLOCK reason=%s\n",robot::stop_reason());
        return;
    }
    chassis.setPose(0,0,0);
    const unsigned start=pros::millis();
    auto log=[&](const char* name,unsigned ms,const char* phase){
        const auto q=chassis.getPose();
        errno=0;const auto p7=pros::c::rotation_get_position(7);const int e7=errno;
        errno=0;const auto p5=pros::c::rotation_get_position(5);const int e5=errno;
        std::printf("DIAG %s %s ms=%u x=%.3f y=%.3f h=%.2f cmdL=%d cmdR=%d p7_cdeg=%ld p5_cdeg=%ld p7_errno=%d p5_errno=%d\n",name,phase,ms,q.x,q.y,q.theta,robot::native_command(false),robot::native_command(true),(long)p7,(long)p5,e7,e5);
        for(int port:{6,4,3,2}){
            errno=0;const double rpm=pros::c::motor_get_actual_velocity(port);const int er=errno;
            errno=0;const auto mv=pros::c::motor_get_voltage(port);const int ev=errno;
            errno=0;const auto ma=pros::c::motor_get_current_draw(port);const int ec=errno;
            errno=0;const double rev=pros::c::motor_get_position(port);const int ep=errno;
            errno=0;const auto faults=pros::c::motor_get_faults(port);const int ef=errno;
            std::printf("DIAG MOTOR %s ms=%u port=%d rpm=%.1f mv=%ld ma=%ld rev=%.4f faults=%lu valid=%d\n",name,ms,port,rpm,(long)mv,(long)ma,rev,(unsigned long)faults,!(er||ev||ec||ep||ef)&&std::isfinite(rpm)&&std::isfinite(rev));
        }
    };
    auto stage=[&](const char* name,float x,float y,float h,int timeout,int kind){
        if(!robot::autonomous_allowed())return false;
        const auto before=chassis.getPose();
        std::printf("DIAG START %s target=(%.3f,%.3f,%.2f) from=(%.3f,%.3f,%.2f) timeout=%d max=%d\n",name,x,y,h,before.x,before.y,before.theta,timeout,kind==2?60:50);
        log(name,0,"START");
        const unsigned t=pros::millis();
        if(kind==2)chassis.turnToHeading(h,timeout,{.maxSpeed=60});
        else chassis.moveToPoint(x,y,timeout,{.forwards=kind==0,.maxSpeed=50});
        unsigned last=0;
        while(robot::autonomous_allowed()){
            const unsigned dt=pros::millis()-t;
            if(dt-last>=200u){last=dt;log(name,dt,"SAMPLE");}
            if(dt>=100u&&!chassis.isInMotion())break;
            if(dt>=static_cast<unsigned>(timeout)+200u){
                chassis.cancelAllMotions();
                std::printf("DIAG WATCHDOG %s native motion did not return\n",name);
                return false;
            }
            pros::delay(10);
        }
        const unsigned elapsed=pros::millis()-t;
        log(name,elapsed,"EXIT");
        const bool owned=robot::autonomous_allowed();
        const auto end=chassis.getPose();
        std::printf("DIAG RESULT %s ms=%u dx=%.3f dy=%.3f dh=%.2f xy_error=%.3f heading_error=%.2f owner_ok=%d reason=%s\n",name,elapsed,end.x-before.x,end.y-before.y,std::remainder(end.theta-before.theta,360.0),std::hypot(end.x-x,end.y-y),std::remainder(h-end.theta,360.0),(int)owned,robot::stop_reason());
        return owned;
    };
    auto pause=[&](const char* name){
        // Stock movement returns with zero output; ensure a stationary measurement window.
        hw::left.move(0);hw::right.move(0);
        std::printf("DIAG PAUSE after=%s 1000ms\n",name);
        const unsigned t=pros::millis();
        while(robot::autonomous_allowed()&&pros::millis()-t<1000u)pros::delay(20);
        if(!robot::autonomous_allowed())return false;
        log(name,pros::millis()-t,"AFTER_PAUSE");
        return true;
    };
    bool ok=stage("FORWARD24",0,24,0,4000,0);
    if(ok)ok=pause("FORWARD24");
    if(ok)ok=stage("REVERSE_TO_ORIGIN",0,0,0,4000,1);
    if(ok)ok=pause("REVERSE_TO_ORIGIN");
    std::printf("DIAG END sequence_complete=%d elapsed_ms=%u reason=%s\n",(int)ok,(unsigned)(pros::millis()-start),robot::stop_reason());
    robot::finish_autonomous();
}

void run_selected() {
    if(selected==Test::powered_diagnostics){powered_diagnostics();return;}
    if(selected==Test::lift_timing){robot::run_lift_timing_test();return;}
    if(selected==Test::pinnacle){pinnacle();return;}
    const bool low=selected==Test::low_power_short;
    if(low&&!supervised_low_power_acknowledged){
        std::printf("AUTON BLOCK: supervised low-power approval absent\n");return;
    }
    // Normal tests have no artificial approval flag; actual health and mode checks remain.
    if(!robot::begin_autonomous(low)){std::printf("AUTON BLOCK: %s\n",robot::stop_reason());return;}
    chassis.setPose(0,0,0); // Physically align robot at the starting mark before Timed Run.
    switch(selected){
    case Test::straight24:straight24();break;
    case Test::straight48:straight48();break;
    case Test::short_move:short_move();break;
    case Test::reverse24:reverse24();break;
    case Test::turn90:turn90();break;
    case Test::turn_minus90:turn_minus90();break;
    case Test::turn180:turn180();break;
    case Test::small_turn:small_turn();break;
    case Test::wraparound:wraparound();break;
    case Test::diagonal:diagonal();break;
    case Test::boomerang:boomerang();break;
    case Test::reverse_boomerang:reverse_boomerang();break;
    case Test::swing:swing();break;
    case Test::chaining:chaining();break;
    case Test::return_to_origin:return_to_origin();break;
    case Test::low_power_short:low_power_short();break;
    case Test::pinnacle:break;
    case Test::lift_timing:break;
    case Test::powered_diagnostics:break;
    }
    chassis.waitUntilDone(); // Only the end of the routine, not between moves.
    motion_log::finish();
    robot::finish_autonomous();
}
}
