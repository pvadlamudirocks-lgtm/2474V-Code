#include "autons.hpp"
#include "chassis.hpp"
#include "robot_runtime.hpp"
#include "motion_log.hpp"
#include <cstdio>
namespace autons {
enum class Test {straight24,straight48,short_move,reverse24,turn90,turn_minus90,turn180,small_turn,wraparound,diagonal,boomerang,reverse_boomerang,swing,chaining,return_to_origin,low_power_short,pinnacle};
// THE TEST SELECTION: edit this one setting, then ordinary pros make.
constexpr Test selected=Test::straight24;
// On-site clearance is not inferred from a successful build or live fault 2.
constexpr bool normal_power_hardware_cleared=false;
constexpr bool supervised_low_power_acknowledged=false;
// INITIAL TEST SETTINGS: one authoritative per-command speed and timeout.
constexpr float straight24_speed=50;
constexpr int straight24_timeout_ms=5000;
void straight24(){chassis.moveToPoint(0,24,straight24_timeout_ms,{.maxSpeed=straight24_speed});}
void straight48(){chassis.moveToPoint(0,48,6000,{.maxSpeed=50});}
void short_move(){chassis.moveToPoint(0,6,2500,{.maxSpeed=40});}
void reverse24(){chassis.moveToPoint(0,-24,5000,{.forwards=false,.maxSpeed=50});}
void turn90(){chassis.turnToHeading(90,2500,{.maxSpeed=50});}
void turn_minus90(){chassis.turnToHeading(-90,2500,{.maxSpeed=50});}
void turn180(){chassis.turnToHeading(180,3500,{.maxSpeed=50});}
void small_turn(){chassis.turnToHeading(15,2000,{.maxSpeed=40});}
void wraparound(){chassis.setPose(0,0,350);chassis.turnToHeading(10,2500,{.maxSpeed=40});}
void diagonal(){chassis.moveToPoint(12,24,5000,{.maxSpeed=50});}
void boomerang(){chassis.moveToPose(12,24,45,5000,{.maxSpeed=50,.lead=.4});}
void reverse_boomerang(){chassis.moveToPose(-12,-24,45,5000,{.forwards=false,.maxSpeed=50,.lead=.4});}
void swing(){chassis.swingToHeading(90,lemlib::DriveSide::LEFT,3000,{.maxSpeed=40});}
void chaining(){
    chassis.moveToPoint(0,12,3000,{.maxSpeed=50,.minSpeed=20,.earlyExitRange=2});
    chassis.moveToPoint(0,24,3000,{.maxSpeed=50});
}
void return_to_origin(){
    chassis.moveToPoint(0,24,5000,{.maxSpeed=50});
    chassis.moveToPoint(0,0,5000,{.forwards=false,.maxSpeed=50});
}
void low_power_short(){chassis.moveToPoint(0,6,2000,{.maxSpeed=30});}
void pinnacle(){
    // Intentionally no unmeasured coordinates or combined actions.
    // 1. Qualify empty start -> alliance goal; 2. preload; 3. matchloader;
    // 4. first stack -> score; 5. second stack -> score.
    // Once qualified, ordinary chassis commands can overlap robot::lift_to(...).
    // Use chassis.waitUntil(distance) for progress-triggered robot::claw/toggle_for.
    std::printf("PINNACLE not enabled: measured route and mechanism qualification required\n");
}
void run_selected(){
    const bool low=selected==Test::low_power_short;
    if((low&&!supervised_low_power_acknowledged)||(!low&&!normal_power_hardware_cleared)){
        robot::disable_robot();
        std::printf("AUTON BLOCK: %s; edit the explicit on-site clearance setting in src/autons.cpp after review\n",low?"supervised low-power acknowledgement absent":"normal-power hardware clearance absent");return;
    }
    if(!robot::begin_autonomous(low)){std::printf("AUTON BLOCK: %s\n",robot::stop_reason());return;}
    chassis.setPose(0,0,0); // Place physically at the starting mark before Timed Run.
    const char* name="";double x=0,y=0,h=0;unsigned budget=5000;
    switch(selected){
    case Test::straight24:name="straight24";y=24;budget=straight24_timeout_ms;break;
    case Test::straight48:name="straight48";y=48;budget=6000;break;
    case Test::short_move:name="short6";y=6;budget=2500;break;
    case Test::reverse24:name="reverse24";y=-24;break;
    case Test::turn90:name="turn90";h=90;budget=2500;break;
    case Test::turn_minus90:name="turn-90";h=-90;budget=2500;break;
    case Test::turn180:name="turn180";h=180;budget=3500;break;
    case Test::small_turn:name="turn15";h=15;budget=2000;break;
    case Test::wraparound:name="wrap350to10";h=10;budget=2500;chassis.setPose(0,0,350);break;
    case Test::diagonal:name="diagonal";x=12;y=24;break;
    case Test::boomerang:name="boomerang";x=12;y=24;h=45;break;
    case Test::reverse_boomerang:name="reverse_boomerang";x=-12;y=-24;h=45;break;
    case Test::swing:name="swing90";h=90;budget=3000;break;
    case Test::chaining:name="chain";y=24;budget=6000;break;
    case Test::return_to_origin:name="return_to_origin";budget=10000;break;
    case Test::low_power_short:name="supervised_short6";y=6;budget=2000;break;
    case Test::pinnacle:name="pinnacle_unqualified";break;
    }
    motion_log::begin(name,x,y,h,budget);
    switch(selected){
    case Test::straight24:straight24();break;case Test::straight48:straight48();break;case Test::short_move:short_move();break;
    case Test::reverse24:reverse24();break;case Test::turn90:turn90();break;case Test::turn_minus90:turn_minus90();break;
    case Test::turn180:turn180();break;case Test::small_turn:small_turn();break;case Test::wraparound:wraparound();break;
    case Test::diagonal:diagonal();break;case Test::boomerang:boomerang();break;case Test::reverse_boomerang:reverse_boomerang();break;
    case Test::swing:swing();break;case Test::chaining:chaining();break;case Test::return_to_origin:return_to_origin();break;
    case Test::low_power_short:low_power_short();break;case Test::pinnacle:pinnacle();break;
    }
    chassis.waitUntilDone(); // Only final routine completion; no inserted waits between moves.
    motion_log::finish();robot::finish_autonomous();
}
}
