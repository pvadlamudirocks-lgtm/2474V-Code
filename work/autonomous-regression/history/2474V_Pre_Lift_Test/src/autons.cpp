#include "autons.hpp"
#include "chassis.hpp"
#include "robot_runtime.hpp"
#include "motion_log.hpp"
#include <cstdio>

namespace autons {
// SELECT A TEST HERE. Ordinary pros make; no commissioning build flags.
enum class Test { straight24, straight48, short_move, reverse24, turn90, turn_minus90,
                  turn180, small_turn, wraparound, diagonal, boomerang, reverse_boomerang,
                  swing, chaining, return_to_origin, low_power_short, pinnacle };


constexpr Test selected = Test::straight24;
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
void pinnacle() {
    // Add measured route here after drive and mechanism qualification.
    // Empty start -> alliance goal; preload; matchloader; stack 1; stack 2.
    // Use robot::lift_to(...) and chassis.waitUntil(...) to overlap movement.
    std::printf("PINNACLE not enabled: measured route and mechanism qualification required\n");
}
void run_selected() {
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
    }
    chassis.waitUntilDone(); // Only the end of the routine, not between moves.
    motion_log::finish();
    robot::finish_autonomous();
}
}
