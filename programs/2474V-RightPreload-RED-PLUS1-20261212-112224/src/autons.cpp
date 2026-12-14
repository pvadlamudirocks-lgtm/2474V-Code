#include "quiet_match.hpp"
#include "simple_auton.hpp"
#include "telemetry_queue.hpp"
#include "motor_health.hpp"
#include "pinnacle_authoring.hpp"
#include "override_routes.hpp"
#include "powered_test_menu.hpp"
#include "autons.hpp"
#include "pinnacle_offline.hpp"
#include "pinnacle_config.hpp"
#include "auton_commands.hpp"
#include "recorded_preload.hpp"
#include "chassis.hpp"
#include "robot_runtime.hpp"
#include "motion_log.hpp"
#include "imu_readiness.hpp"
#include "pros/imu.h"
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cerrno>
#include "pros/motors.h"
#include "pros/rotation.h"

namespace autons {
// Measured height authoring (examples only; no existing route is changed):
//   robot::auton::raiseLiftHeight(6.0, robot::geometry::HeightReference::lower)
//   robot::pinnacle::author::liftHeight(13.25, robot::geometry::HeightReference::upper, 4000)
// Both convert to existing degree commands; preflight/ownership/travel checks remain.
// SELECT A TEST HERE. Ordinary pros make; no commissioning build flags.
enum class Test { straight24, straight48, short_move, reverse24, turn90, turn_minus90,
                  turn180, small_turn, wraparound, diagonal, boomerang, reverse_boomerang,
                  swing, chaining, return_to_origin, low_power_short, pinnacle, pinnacle_commands, lift_timing, powered_diagnostics, pinnacle_v3, pinnacle_calibration, pinnacle_optimized, pinnacle_skills, pinnacle_second_score, lift_drive_overlap, pinnacle_offline, stationary_preload, school_preload };


// Default stays on the physically tested rollback. A build flag selects the new
// interface without editing either route: -DVALKYRIE_AUTON_COMMAND_INTERFACE=1.
#ifndef VALKYRIE_AUTON_COMMAND_INTERFACE
#define VALKYRIE_AUTON_COMMAND_INTERFACE 2
#endif
// 0 = V8 rollback, 1 = V12A command route, 2 = isolated diagnostics.
// 3 = new V3 recorded preload route (UNLOADED test only).
// 4 = confirmed V3 pose approach, release at measured endpoint, manual correction.
// 5 = successful recorded preload only (15 s).
// 6 = recorded preload + stack route, SKILLS unloaded practice (60 s).
// 7 = recorded preload + alternative second Alliance Goal release, SKILLS unloaded (60 s).
constexpr int diagnostic_case = 1; // 0..5 isolated; 6/7 powered offsets; 8 passive offsets (standalone or disabled)
static_assert(diagnostic_case >= 0 && diagnostic_case <= 8, "invalid diagnostic case");
#if VALKYRIE_AUTON_COMMAND_INTERFACE == 2
// Supervised full school preload; stationary_preload selects the isolated diagnostic.
constexpr Test selected = Test::powered_diagnostics;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 1
constexpr Test selected = Test::pinnacle_commands;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 0
constexpr Test selected = Test::pinnacle;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 3
constexpr Test selected = Test::pinnacle_v3;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 4
constexpr Test selected = Test::pinnacle_calibration;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 5
constexpr Test selected = Test::pinnacle_optimized;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 6
constexpr Test selected = Test::pinnacle_skills;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 7
constexpr Test selected = Test::pinnacle_second_score;
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 8
constexpr Test selected = Test::pinnacle_offline; // default-denied until physical qualification
#elif VALKYRIE_AUTON_COMMAND_INTERFACE == 9
constexpr Test selected = Test::pinnacle_offline; // dispatch explicitly locked below
#else
#error VALKYRIE_AUTON_COMMAND_INTERFACE must be 0 through 9
#endif

// NEW COMMAND INTERFACE. Keep Test::pinnacle selected until supervised testing.
// Add/remove/reorder commands AND their explicit safety checks here.
// Anchors are the single source of truth for moves and measured arrival gates.
void pinnacle_commands() {
    using namespace robot::auton;
    constexpr Pose clear{0.021f, 20.308f, 0};
    constexpr float initial_heading=298.38f;
    constexpr Pose staging{-18.874f, 17.003f, 213.55f};
    constexpr float goal_heading=253.21f;
    constexpr Pose approach{staging.x, staging.y, goal_heading};
    constexpr Pose goal{-26.130f, 15.432f, goal_heading};
    constexpr double clearance=361.67;
    runAutonomous({
        setStartPose(0, 0, 0),
        closeClaw(),
        moveToPoint(clear, 3500, {.maxSpeed=65}).stage(4),
        checkPosition(clear), // <=2 inches
        turnToHeading(initial_heading, 2200, {.maxSpeed=55}).stage(5),
        checkHeading(initial_heading), // <=8 degrees
        moveToPoint(staging, 3500, {.maxSpeed=65}).stage(8),
        checkPosition(staging),
        turnToHeading(staging.heading, 900, {.maxSpeed=55}).stage(10),
        requireLiftStaging(staging), // <=2 inches AND <=8 degrees
        raiseLift(clearance).stage(11),
        waitForLift(), // 4 degrees for 200 ms; PI serviced throughout
        requireLiftClearance(clearance),
        turnToHeading(goal_heading, 1800, {.maxSpeed=55}).stage(12),
        requireApproach(approach), // staging pose AND settled clearance
        moveToPoint(goal, 2500, {.maxSpeed=40}).stage(9),
        checkFinalPosition(goal), // <=1 inch; heading >4 degrees warns only
        lowerLift(0).stage(2),
        waitForLift(),
        holdForRelease(200).stage(3),
        verifyRelease(goal), // stopped, <=1 inch, lift settled within 4 degrees
        openClaw(),
        stopAndRelease()
    });
}

// New route from Pinnacle_Route_V3, 2026-11-28. Unloaded open-field test only.
// R2 #2, #4, #6 and first OPEN sample at 30700 ms supply the anchors.
// After verified release, reverse once to R2 #9; no matchloader commands.
void pinnacle_v3() {
    using namespace robot::auton;
    constexpr Pose clear{1.371f, 21.000f, 0.49f};
    constexpr float transit_heading = 279.68f;
    // #4 is the transit endpoint. The later turn shifts the recorded pose
    // by about 0.44 in; retain the same target XY for the executor's staging gate.
    constexpr Pose staging{-20.051f, 24.764f, 232.50f};
    constexpr Pose goal{-28.117f, 18.323f, 232.50f};
    constexpr Pose backoff{-25.665f, 19.691f, 232.95f};
    constexpr double clearance = 237.04;
    telemetry::printf("PINNACLE V3 PRELOAD + BACKOFF: unloaded only; clearance=237.04; release target=0; no matchloader\n");
    runAutonomous({
        setStartPose(0, 0, 0),
        closeClaw(),
        moveToPoint(clear, 3500, {.maxSpeed=65}).stage(4),
        checkPosition(clear),
        // Combine the two same-direction manual turns before the transit.
        turnToHeading(transit_heading, 2200, {.maxSpeed=55}).stage(5),
        checkHeading(transit_heading),
        moveToPoint(staging, 3500, {.maxSpeed=65}).stage(8),
        checkPosition(staging),
        // Align once before raising; no extra turn at raised lift height.
        turnToHeading(staging.heading, 1800, {.maxSpeed=55}).stage(10),
        requireLiftStaging(staging),
        raiseLift(clearance).stage(11),
        waitForLift(),
        requireLiftClearance(clearance),
        requireApproach(staging),
        moveToPoint(goal, 2500, {.maxSpeed=40}).stage(9),
        checkFinalPosition(goal),
        lowerLift(0).stage(2),
        waitForLift(),
        holdForRelease(200).stage(3),
        verifyRelease(goal),
        openClaw(),
        moveToPoint(backoff, 2000, {.forwards=false,.maxSpeed=30}).stage(13),
        checkPosition(backoff),
        stopAndRelease()
    });
}

// Calibration-only route: preserve confirmed motion, release at measured endpoint, no retreat.
void pinnacle_calibration() {
    using namespace robot::auton;
    constexpr Pose clear{1.371f, 21.000f, 0.49f};
    constexpr float transit_heading = 279.68f;
    // #4 is the transit endpoint. The later turn shifts the recorded pose
    // by about 0.44 in; retain the same target XY for the executor's staging gate.
    constexpr Pose staging{-20.051f, 24.764f, 232.50f};
    constexpr Pose goal{-30.981f, 17.934f, 244.10f};
    // Measured scoring endpoint confirmed by the driver; not a motion target.
    constexpr Pose release_anchor{-29.327f, 19.132f, 243.70f};
    constexpr double clearance = 237.04;
    telemetry::printf("PINNACLE CALIBRATION: V3 setback with raised-lift moveToPose 244.10; target shifted 3 inches forward; automatic claw release; no retreat\n");
    runAutonomous({
        setStartPose(0, 0, 0),
        closeClaw(),
        moveToPoint(clear, 3500, {.maxSpeed=65}).stage(4),
        checkPosition(clear),
        // Combine the two same-direction manual turns before the transit.
        turnToHeading(transit_heading, 2200, {.maxSpeed=55}).stage(5),
        checkHeading(transit_heading),
        moveToPoint(staging, 3500, {.maxSpeed=65}).stage(8),
        checkPosition(staging),
        // Align once before raising; no extra turn at raised lift height.
        turnToHeading(staging.heading, 1800, {.maxSpeed=55}).stage(10),
        requireLiftStaging(staging),
        raiseLift(clearance).stage(11),
        waitForLift(),
        requireLiftClearance(clearance),
        requireApproach(staging),
        // Finish XY and heading together while lift is at clearance.
        moveToPose(goal, 2500, {.lead=.6f, .maxSpeed=40}).stage(9),
        checkFinalPosition(goal),
        lowerLift(0).stage(2),
        waitForLift(),
        holdForRelease(200).stage(3),
        verifyRelease(release_anchor),
        openClaw(),
        stopForCalibration().stage(14)
    });
    if(std::strcmp(robot::stop_reason(), "pinnacle commands complete")==0){
        const auto q=chassis.getPose();
        telemetry::printf("CALIBRATION ARRIVAL x=%.3f y=%.3f h=%.2f; see PINNACLE CLAW OPEN or CALIBRATION RELEASE SKIPPED; R2 before and after correction once ROUTE START appears\n",q.x,q.y,q.theta);
    }else telemetry::printf("CALIBRATION NOT READY reason=%s; do not adjust on this run\n",robot::stop_reason());
}

void pinnacle_optimized() {
    using namespace robot::auton;
    // New positive-X route from the manually recorded preload; exclude wall pin.
    // X/Y in inches; heading CW from +Y. Lift in P16 degrees.
    constexpr RecordedPreload route{
        .clear={-0.021f,3.278f,0.06f}, // before recorded right turn
        .goal={13.762f,9.899f,62.51f}, // first claw opening
        .retreat={5.412f,6.794f,65.48f}, // first reverse endpoint
        .clearance=280.81, // initial smaller lift, not later 393/432 excursion
        .score=117.60,
        .toggle_ms=395, // restore original EZ-Template full-power pulse
        .clear_speed=35,.turn_speed=45,.approach_speed=45,.reverse_speed=40
    };
    if constexpr(selected == Test::pinnacle_skills) {
        // Recorded Nov 28: markers 1..5 plus clearance detour from continuous samples.
        // IMPORTANT: actual pickup was -55.55 P16 degrees; below qualified envelope.
        // Zero is an UNLOADED route-test substitute, NOT a verified stack-grab height.
        constexpr RecordedStack stack{
            .open={10.809f,3.588f,123.05f},
            .grab={14.771f,1.299f,144.42f},
            .retreat={8.955f,9.139f,136.78f},
            .align_forward={9.657f,6.833f,104.76f},
            .align_reverse={4.897f,8.736f,106.16f},
            .staging={5.139f,8.818f,77.78f},
            .goal={12.903f,11.154f,74.97f},
            .release={12.871f,11.140f,74.87f},
            .pickup=0.0,.recorded_pickup=-55.55,.carry=281.08,.score=113.64, // #3 and #4 differ by only 0.97 degrees
            .approach_speed=30,.reverse_speed=35,.turn_speed=40
        };
        runRecordedPreload(route,&stack);
    } else if constexpr(selected == Test::pinnacle_second_score) {
        // Rerecorded Nov 28: available log begins at ms=21740, already OPEN.
        // Direct approach from first retreat to that sample is INFERRED, open field only.
        // Negative pickup angles are unqualified; use zero for both unloaded stages.
        constexpr RecordedSecondScore second{
            .open={15.176f,28.518f,37.15f},
            .grab={16.293f,29.783f,36.96f},
            .return_stage={16.565f,23.360f,165.32f},
            .turn_pose={15.785f,28.946f,166.41f},
            .goal={17.310f,21.845f,157.17f},
            .release={17.295f,21.867f,156.92f},
            .open_height=0.0,.recorded_open_height=-44.83,
            .grab_height=0.0,.recorded_grab_height=-44.92,.clearance=330.38,.score=63.54,
            .approach_speed=40,.turn_speed=40
        };
        runRecordedPreload(route,nullptr,&second);
    } else runRecordedPreload(route);
}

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
    chassis.swingToHeading(h,lemlib::DriveSide::LEFT,timeout,{.maxSpeed=40,.minSpeed=35,.earlyExitRange=1.0f});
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
        .maxSpeed=65,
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

// Isolated local-frame tests: one Timed Run, one motion, no mechanism commands.
// Physically align at the origin each run; reverse/CCW are independent tests.
// No controller gains, current limits, fault policies or scoring routes changed.
void powered_diagnostics(int case_id=diagnostic_case) {
    struct Trial { const char* name; float x,y,h; int timeout,kind; };
    constexpr Trial trials[] = {
        {"STATIONARY",0,0,0,10000,0},
        {"FORWARD24",0,24,0,4000,1},
        {"REVERSE24",0,-24,0,4000,2},
        {"TURN_CW90",0,0,90,2500,3},
        {"TURN_CCW90",0,0,-90,2500,3},
        {"DIAGONAL",12,24,0,5000,1}
    };
    if(case_id<0||case_id>5)return;
    const auto test = trials[case_id];
    const int max_speed=50;
    // Normal runtime authorization: no Pinnacle trace/current exception.
    telemetry::printf("QUALIFICATION %s EMPTY FIELD; lift home; A/disable stops; one test per run\n",test.name);
    if(!robot::begin_autonomous(false,true)){
        telemetry::printf("QUAL BLOCK reason=%s\n",robot::stop_reason());return;
    }
    chassis.setPose(0,0,0);
    const unsigned started=pros::millis();
    const auto origin=chassis.getPose();
    errno=0;const double imu0=hw::imu.get_rotation();const int ei0=errno;
    unsigned incomplete_motor_records=0;
    lemlib::Pose previous_profile=origin;unsigned previous_profile_ms=0;bool have_profile=false;
    auto log=[&](const char* phase){
        const auto q=chassis.getPose();
        errno=0;const double imu=hw::imu.get_rotation();const int ei=errno;
        errno=0;const auto p7=pros::c::rotation_get_position(7);const int e7=errno;
        errno=0;const auto p5=pros::c::rotation_get_position(5);const int e5=errno;
        bool valid=!ei0&&!ei&&!e7&&!e5&&std::isfinite(imu0)&&std::isfinite(imu)&&
            std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.theta)&&p7!=PROS_ERR&&p5!=PROS_ERR;
        telemetry::printf("QUAL %s %s ms=%u x=%.3f y=%.3f h=%.2f imu_raw=%.3f imu_delta=%.3f p7_cdeg=%ld p5_cdeg=%ld cmdL=%d cmdR=%d valid=%d\n",
            test.name,phase,(unsigned)(pros::millis()-started),q.x,q.y,q.theta,imu,imu-imu0,(long)p7,(long)p5,robot::native_command(false),robot::native_command(true),(int)valid);
        double profile_rpm[4]{NAN,NAN,NAN,NAN};unsigned profile_index=0;
        for(int port:{6,4,3,2}){
            errno=0;const double rpm=pros::c::motor_get_actual_velocity(port);const int er=errno;
            profile_rpm[profile_index++]=!er&&std::isfinite(rpm)?rpm:NAN;
            errno=0;const auto mv=pros::c::motor_get_voltage(port);const int ev=errno;
            errno=0;const auto ma=pros::c::motor_get_current_draw(port);const int ec=errno;
            errno=0;const double rev=pros::c::motor_get_position(port);const int ep=errno;
            errno=0;const auto faults=pros::c::motor_get_faults(port);const int ef=errno;
            const bool motor_valid=!(er||ev||ec||ep||ef)&&std::isfinite(rpm)&&std::isfinite(rev)&&ma>=0;
            if(!motor_valid)++incomplete_motor_records;
            telemetry::printf("QUAL MOTOR %s ms=%u port=%d rpm=%.1f mv=%ld ma=%ld rev=%.4f faults=%lu valid=%d\n",
                test.name,(unsigned)(pros::millis()-started),port,rpm,(long)mv,(long)ma,rev,(unsigned long)faults,(int)motor_valid);
        }
        if constexpr(robot::quiet_match::enabled){
            const unsigned ms=pros::millis()-started;
            const double dt=have_profile&&ms>previous_profile_ms?(ms-previous_profile_ms)/1000.0:0;
            const double ips=dt>0&&valid?std::hypot(q.x-previous_profile.x,q.y-previous_profile.y)/dt:NAN;
            const double dps=dt>0&&valid?std::remainder(double(q.theta-previous_profile.theta),360.0)/dt:NAN;
            telemetry::printf("QUAL PROFILE %s %s ms=%u x=%.3f y=%.3f h=%.2f ips=%.2f dps=%.2f L127=%d R127=%d rpm6=%.1f rpm4=%.1f rpm3=%.1f rpm2=%.1f valid=%d\n",
                test.name,phase,ms,q.x,q.y,q.theta,ips,dps,robot::native_command(false),robot::native_command(true),profile_rpm[0],profile_rpm[1],profile_rpm[2],profile_rpm[3],int(valid));
            have_profile=valid;previous_profile=q;previous_profile_ms=ms;
        }
        return valid;
    };
    telemetry::printf("QUAL TARGET x=%.3f y=%.3f h=%.2f timeout=%d max=%g kind=%d\n",test.x,test.y,test.h,test.timeout,test.kind?max_speed:0.0f,test.kind);
    bool ok=robot::autonomous_allowed()&&log("START");
    const char* result=ok?"completed":"preflight/telemetry";
    const unsigned motion_start=pros::millis();
    if(ok&&test.kind!=0){
        if(test.kind==3)chassis.turnToHeading(test.h,test.timeout,{.maxSpeed=max_speed,.minSpeed=0,.earlyExitRange=0.0f});
        else chassis.moveToPoint(test.x,test.y,test.timeout,{.forwards=test.kind==1,.maxSpeed=float(max_speed)});
    }
    unsigned last=0,profile_at=0;lemlib::Pose profile_pose=origin;bool profile_valid=true;
    while(ok){
        if(!robot::autonomous_allowed()){ok=false;result=robot::stop_reason();break;}
        const unsigned elapsed=pros::millis()-motion_start;
        if constexpr(robot::quiet_match::enabled){
            if(test.kind!=0&&elapsed-profile_at>=100u){
                const auto p=chassis.getPose();const bool good=std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.theta);
                const double dt=(elapsed-profile_at)/1000.0;
                telemetry::printf("QUAL SPEED %s ms=%u x=%.3f y=%.3f h=%.2f ips=%.2f dps=%.2f L127=%d R127=%d valid=%d\n",
                    test.name,elapsed,p.x,p.y,p.theta,good&&profile_valid?std::hypot(p.x-profile_pose.x,p.y-profile_pose.y)/dt:NAN,
                    good&&profile_valid?std::remainder(double(p.theta-profile_pose.theta),360.0)/dt:NAN,robot::native_command(false),robot::native_command(true),int(good));
                profile_pose=p;profile_valid=good;profile_at=elapsed;
            }
        }
        if(elapsed-last>=250u){last=elapsed;if(!log("SAMPLE")){ok=false;result="invalid telemetry";break;}}
        if(test.kind==0){if(elapsed>=static_cast<unsigned>(test.timeout))break;}
        else {
            if(elapsed>=100u&&!chassis.isInMotion())break;
            if(elapsed>=static_cast<unsigned>(test.timeout)+200u){ok=false;result="native motion watchdog";break;}
        }
        pros::delay(10);
    }
    const unsigned elapsed=pros::millis()-motion_start;
    if(ok&&!log("EXIT")){ok=false;result="invalid exit telemetry";}
    // Revoke output and drain the native task before the operator measures.
    // No pause or automatic next movement; all tests terminate independently.
    const bool owned=robot::autonomous_allowed();
    if(!owned&&ok){ok=false;result=robot::stop_reason();}
    robot::finish_autonomous();
    const auto end=chassis.getPose();
    const bool valid_end=log("STOPPED");
    telemetry::printf("QUAL RESULT %s elapsed_ms=%u dx=%.3f dy=%.3f dh=%.2f xy_error=%.3f heading_error=%.2f completed=%d reason=%s\n",
        test.name,elapsed,end.x-origin.x,end.y-origin.y,std::remainder(double(end.theta-origin.theta),360.0),
        std::hypot(end.x-test.x,end.y-test.y),std::remainder(double(test.h-end.theta),360.0),(int)(ok&&valid_end),valid_end?result:"invalid stopped telemetry");
    telemetry::printf("QUAL MOTOR EVIDENCE incomplete_records=%u; optional telemetry only; review physical endpoint and safety results\n",incomplete_motor_records);
    telemetry::printf("QUAL END: disable before approaching robot; measure physical endpoint; no further motion\n");
}

// One full revolution made from four bounded 90-degree native turns.
// Read-only estimates: never write the chassis geometry or retare sensors here.
void offset_calibration(int case_id=diagnostic_case) {
    constexpr double pi=3.14159265358979323846;
    // Match the currently archived src/chassis.cpp: non-reversed, 1:1 trackers.
    constexpr double vertical_diameter=1.9585, horizontal_diameter=2.000;
    if(case_id!=6&&case_id!=7)return;
    const int sign=case_id==6?1:-1;
    constexpr int speed=50, timeout=2500;
    constexpr unsigned deadline=13500;
    struct Reading { double imu=0; long p7=0,p5=0; double x=0,y=0,h=0; };
    auto read=[](Reading& r){
        errno=0;r.imu=hw::imu.get_rotation();const int ei=errno;
        errno=0;r.p7=pros::c::rotation_get_position(7);const int e7=errno;
        errno=0;r.p5=pros::c::rotation_get_position(5);const int e5=errno;
        const auto pose=chassis.getPose();r.x=pose.x;r.y=pose.y;r.h=pose.theta;
        return !(ei||e7||e5)&&r.p7!=PROS_ERR&&r.p5!=PROS_ERR&&std::isfinite(r.imu)&&
            std::isfinite(r.x)&&std::isfinite(r.y)&&std::isfinite(r.h);
    };
    unsigned reported_flags[22]{};
    auto drive_health=[&](bool& stopped){
        stopped=true;
        for(int port:{6,4,3,2}){
            errno=0;const auto flags=pros::c::motor_get_faults(port);const int ef=errno;
            errno=0;const double rpm=pros::c::motor_get_actual_velocity(port);const int er=errno;
            // Bits 2 and 4 are reports of experienced faults; do not abort solely
            // on these reports. Runtime still enforces its current/temperature limits.
            if(er||!std::isfinite(rpm)||robot::motor_health::blocking_report(flags,!ef&&flags!=unsigned(PROS_ERR))){
                telemetry::printf("OFFSET BLOCK drive port=%d flags=%lu telemetry_errno=%d/%d\n",port,(unsigned long)flags,ef,er);
                return false;
            }
            if(!ef&&flags!=unsigned(PROS_ERR)&&flags!=reported_flags[port]){
                telemetry::printf("OFFSET MOTOR WARNING port=%d flags=%lu; runtime current/temperature guards retained\n",port,(unsigned long)flags);
                reported_flags[port]=flags;
            }
            stopped=stopped&&std::abs(rpm)<=5.0;
        }
        return true;
    };
    telemetry::printf("OFFSET CALIBRATION %s; EMPTY FIELD; lift home; max=%d; A/disable stops\n",sign>0?"CW":"CCW",speed);
    bool stopped=false;
    if(!drive_health(stopped)||!stopped){telemetry::printf("OFFSET BLOCK: drive telemetry/health and stationary check failed\n");return;}
    if(!robot::begin_autonomous(false,true)){telemetry::printf("OFFSET BLOCK: %s\n",robot::stop_reason());return;}
    const unsigned start=pros::millis();
    chassis.setPose(0,0,0);
    const auto active=[&](){return robot::autonomous_allowed()&&pros::millis()-start<deadline;};
    Reading first{},previous{},last{};
    bool ok=active()&&drive_health(stopped)&&stopped&&read(first);
    previous=first;last=first;
    const char* reason=ok?"complete":"preflight";
    if(ok)telemetry::printf("OFFSET START imu=%.3f p7=%ld p5=%ld x=%.3f y=%.3f\n",first.imu,first.p7,first.p5,first.x,first.y);
    for(int i=1;i<=4&&ok;++i){
        if(!active()||!drive_health(stopped)||!stopped){ok=false;reason="stage preflight";break;}
        // AUTO chooses the short 90-degree path, including 270 -> 0.
        // Check signed raw IMU travel afterwards to catch wrong direction/early exit.
        const float target=static_cast<float>(sign*i*90);
        const unsigned t=pros::millis();
        chassis.turnToHeading(target,timeout,{.maxSpeed=speed});
        bool finished=false;
        unsigned sample=t;
        while(active()){
            if(!drive_health(stopped)||!read(last)){ok=false;reason="motion telemetry/fault";break;}
            const unsigned now=pros::millis();
            if(now-sample>=250u){sample=now;telemetry::printf("OFFSET SAMPLE stage=%d ms=%u imu=%.3f p7=%ld p5=%ld\n",i,now-start,last.imu-first.imu,last.p7,last.p5);}
            if(now-t>=100u&&!chassis.isInMotion()){finished=true;break;}
            if(now-t>=static_cast<unsigned>(timeout)+150u){ok=false;reason="motion watchdog";break;}
            pros::delay(20);
        }
        if(!ok||!finished||!active()){ok=false;if(!active())reason="mode/owner/deadline";break;}
        if(hw::left.move(0)!=1||hw::right.move(0)!=1){ok=false;reason="zero write";break;}
        // Require a 200ms stationary window, bounded by a 650ms settle budget.
        const unsigned settle=pros::millis();unsigned stable=0;
        while(active()&&pros::millis()-settle<650u){
            if(!drive_health(stopped)||!read(last)){ok=false;reason="settle telemetry/fault";break;}
            if(stopped){if(stable==0)stable=pros::millis();if(pros::millis()-stable>=200u)break;}
            else stable=0;
            pros::delay(20);
        }
        if(!ok||!active()||stable==0||pros::millis()-stable<200u||!stopped){ok=false;reason="settle not confirmed";break;}
        const double step=last.imu-previous.imu,total=last.imu-first.imu;
        const double radians=step*pi/180.0;
        // +CW heading, +forward P7, +left P5 => both travel negative
        // in a CW turn for positive (right/front) LemLib offsets.
        if(std::abs(total-sign*i*90.0)>6.0||std::abs(step-sign*90.0)>12.0){ok=false;reason="rotation outside expected range";break;}
        const double v=-(double(last.p7)-double(previous.p7))*pi*vertical_diameter/36000.0/radians;
        const double h=-(double(last.p5)-double(previous.p5))*pi*horizontal_diameter/36000.0/radians;
        telemetry::printf("OFFSET QUARTER stage=%d delta_deg=%.3f total_deg=%.3f p7_offset=%+.4f p5_offset=%+.4f x=%.3f y=%.3f\n",i,step,total,v,h,last.x,last.y);
        previous=last;
    }
    if(!active()){ok=false;reason="mode/owner/deadline";}
    const double angle=last.imu-first.imu;
    const double dp7=double(last.p7)-double(first.p7),dp5=double(last.p5)-double(first.p5);
    robot::finish_autonomous();
    if(!ok||std::abs(angle-sign*360.0)>6.0){
        telemetry::printf("OFFSET INVALID reason=%s angle=%.3f; no recommendation\n",ok?"total rotation":reason,angle);return;
    }
    const double v=-dp7*pi*vertical_diameter/36000.0/(angle*pi/180.0);
    const double h=-dp5*pi*horizontal_diameter/36000.0/(angle*pi/180.0);
    telemetry::printf("OFFSET RESULT direction=%s angle_deg=%.3f p7_delta_cdeg=%.0f p5_delta_cdeg=%.0f p7_offset=%+.4f p5_offset=%+.4f elapsed_ms=%u\n",sign>0?"CW":"CCW",angle,dp7,dp5,v,h,(unsigned)(pros::millis()-start));
    telemetry::printf("OFFSET END: estimates only; disable before measuring physical center shift; compare both directions; no config changed\n");
}


// Passive build: no ownership acquisition, no pose reset, no motor writes.
// The main service is not started in this build. Read only in disabled or standalone non-autonomous operation.
bool passive_offset_mode() {
    return selected==Test::powered_diagnostics && diagnostic_case==8;
}
void passive_offset_recorder(void*) {
    constexpr double pi=3.14159265358979323846;
    constexpr double d7=1.9585,d5=2.000;
    struct Raw { double yaw=0; long p7=0,p5=0; };
    const auto permitted=[](){
        return pros::competition::is_disabled() ||
               (!pros::competition::is_connected() && !pros::competition::is_autonomous());
    };
    const auto read=[&](Raw& r){
        if(!permitted())return false;
        errno=0;const auto status=static_cast<unsigned>(pros::c::imu_get_status(20));
        if(errno||!robot::commissioning::imu_status_ready(status))return false;
        errno=0;r.yaw=hw::imu.get_rotation();const int e0=errno;
        errno=0;r.p7=pros::c::rotation_get_position(7);const int e7=errno;
        errno=0;r.p5=pros::c::rotation_get_position(5);const int e5=errno;
        return !e0&&!e7&&!e5&&std::isfinite(r.yaw)&&r.p7!=PROS_ERR&&r.p5!=PROS_ERR&&permitted();
    };
    telemetry::printf("PASSIVE OFFSET MODE: NO DRIVER OR AUTON MOTION DISPATCH. STANDALONE OR DISABLED. R2 start/end.\n");
    bool recording=false, previous=true, was_permitted=false;
    Raw first{};unsigned last=0, last_wait=0;
    for(;;){
        if(!permitted()){
            if(recording)telemetry::printf("PASSIVE INVALID: mode changed; discard trial\n");
            if(pros::millis()-last_wait>=1000u){last_wait=pros::millis();telemetry::printf("PASSIVE WAIT: competition enabled; use standalone or disabled mode\n");}
            recording=false;previous=true;was_permitted=false;pros::delay(50);continue;
        }
        if(!was_permitted){telemetry::printf("PASSIVE READY: R2 at rest to start/end; wheel-only, stationary, or manual chassis rotation\n");was_permitted=true;}
        errno=0;const int b=hw::controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        const bool button_valid=!errno&&(b==0||b==1);
        const bool mark=button_valid&&b==1&&!previous;
        previous=!button_valid||b==1;
        Raw r{};
        if((recording||mark)&&(!button_valid||!read(r))){
            if(recording||mark)telemetry::printf("PASSIVE INVALID: sensor/controller/mode; discard trial\n");
            recording=false;pros::delay(50);continue;
        }
        if(mark&&!recording){
            first=r;recording=true;last=pros::millis();
            telemetry::printf("PASSIVE START yaw=%.4f p7=%ld p5=%ld\n",r.yaw,r.p7,r.p5);
        }else if(recording){
            const double a=r.yaw-first.yaw, p7=double(r.p7)-double(first.p7), p5=double(r.p5)-double(first.p5);
            if(mark){
                recording=false;
                telemetry::printf("RAW RESULT imu_delta_deg=%.4f p7_start=%ld p7_end=%ld p7_delta_cdeg=%.0f p5_start=%ld p5_end=%ld p5_delta_cdeg=%.0f\n",a,first.p7,r.p7,p7,first.p5,r.p5,p5);
                if(std::abs(a)<270.0||std::abs(a)>450.0){telemetry::printf("RAW END: wheel/stationary trial recorded; no full-turn offset estimate\n");}
                else{
                    const double theta=a*pi/180.0;
                    const double v=-p7*pi*d7/36000.0/theta,h=-p5*pi*d5/36000.0/theta;
                    telemetry::printf("PASSIVE RESULT direction=%s angle_deg=%.3f p7_delta_cdeg=%.0f p5_delta_cdeg=%.0f p7_offset=%+.4f p5_offset=%+.4f\n",a>0?"CW":"CCW",a,p7,p5,v,h);
                    telemetry::printf("PASSIVE END: estimates only; check center displacement and repeat opposite direction; no config changed\n");
                }
            }else if(pros::millis()-last>=100u){
                last=pros::millis();
                const auto q=chassis.getPose();
                telemetry::printf(
                    "PASSIVE SAMPLE angle_deg=%.3f p7_delta_cdeg=%.0f p5_delta_cdeg=%.0f x=%.3f y=%.3f h=%.2f\n",
                    a,p7,p5,q.x,q.y,q.theta
                );
            }
        }
        pros::delay(20);
    }
}
void start_passive_offset_recorder(){
    if(!passive_offset_mode())return;
    static pros::Task task(passive_offset_recorder,nullptr,"passive offsets");(void)task;
}

bool school_preload_mode() { return !robot::test_menu::enabled&&selected==Test::school_preload; }

bool scoring_calibration_mode() { return selected==Test::pinnacle_calibration || selected==Test::pinnacle_optimized || selected==Test::pinnacle_skills || selected==Test::pinnacle_second_score; }
bool pinnacle_optimization_mode() { return selected==Test::pinnacle_optimized || selected==Test::pinnacle_skills || selected==Test::pinnacle_second_score; }

static_assert(!robot::test_menu::enabled||(VALKYRIE_AUTON_COMMAND_INTERFACE==2&&VALKYRIE_PINNACLE_CALIBRATION_MODE==0),"Powered test menu requires isolated Interface2, Calibration0 build");
static void run_powered_test_menu(){
    namespace menu=robot::test_menu;
    const auto current=[](){return menu::Mode{pros::competition::is_connected()!=0,pros::competition::is_competition_switch()!=0,
        pros::competition::is_field_control()!=0,pros::competition::is_autonomous()!=0,pros::competition::is_disabled()!=0};};
    const auto chosen=menu::selection.take(pros::millis(),current());
    if(chosen==menu::Test::none){telemetry::printf("TEST BLOCK: no fresh explicit selection or not enabled non-field competition switch\n");return;}
    telemetry::printf("TEST START name=%s; unloaded; A/disable stops; no automatic next test\n",menu::name(chosen));
    if(chosen==menu::Test::stationary){powered_diagnostics(0);return;}
    if(chosen==menu::Test::forward24){powered_diagnostics(1);return;}
    if(chosen==menu::Test::reverse24){powered_diagnostics(2);return;}
    if(chosen==menu::Test::cw90){powered_diagnostics(3);return;}
    if(chosen==menu::Test::ccw90){powered_diagnostics(4);return;}
    if(chosen==menu::Test::diagonal){powered_diagnostics(5);return;}
    if(chosen==menu::Test::offset_cw||chosen==menu::Test::offset_ccw){offset_calibration(chosen==menu::Test::offset_cw?6:7);return;}
    if(chosen==menu::Test::lift_timing){robot::run_lift_timing_test();return;}
    if(chosen==menu::Test::overlap){robot::auton::runLiftDriveOverlapDiagnostic();return;}
    if(chosen==menu::Test::segment&&!menu::validSegment(menu::segment_trial)){telemetry::printf("TEST BLOCK: no surveyed and reviewed unloaded segment\n");return;}
    if(!robot::begin_autonomous(false)){telemetry::printf("TEST BLOCK: %s\n",robot::stop_reason());return;}
    const unsigned started=pros::millis();
    if(chosen==menu::Test::segment){
        const auto& s=menu::segment_trial;
        chassis.setPose(s.start.x,s.start.y,s.start.heading);
        motion_log::begin("surveyed_segment",s.target.x,s.target.y,s.target.heading,s.timeout,s.kind==menu::SegmentKind::heading?Check::heading:s.kind==menu::SegmentKind::point?Check::position:Check::pose);
        if(s.kind==menu::SegmentKind::heading)chassis.turnToHeading(s.target.heading,s.timeout,{.maxSpeed=int(s.max_speed)});
        else if(s.kind==menu::SegmentKind::point)chassis.moveToPoint(s.target.x,s.target.y,s.timeout,{.forwards=!s.reverse,.maxSpeed=s.max_speed});
        else chassis.moveToPose(s.target.x,s.target.y,s.target.heading,s.timeout,{.forwards=!s.reverse,.horizontalDrift=s.horizontal_drift,.lead=s.lead,.maxSpeed=s.max_speed});
    }else{
        chassis.setPose(0,0,0);
        switch(chosen){
        case menu::Test::forward24:straight24();break;case menu::Test::forward48:straight48();break;
        case menu::Test::short6:short_move();break;case menu::Test::reverse24:reverse24();break;
        case menu::Test::cw90:turn90();break;case menu::Test::ccw90:turn_minus90();break;
        case menu::Test::turn180:turn180();break;case menu::Test::turn15:small_turn();break;
        case menu::Test::wrap:wraparound();break;case menu::Test::diagonal:diagonal();break;
        case menu::Test::boomerang:boomerang();break;case menu::Test::reverse_boomerang:reverse_boomerang();break;
        case menu::Test::swing:swing();break;case menu::Test::chain:chaining();break;
        case menu::Test::return_origin:return_to_origin();break;
        default:robot::finish_autonomous();telemetry::printf("TEST BLOCK: unsupported selection\n");return;
        }
    }
    bool returned=false,seen=false;
    while(robot::autonomous_allowed()&&menu::mayRun(current())&&pros::millis()-started<13500u){
        const bool moving=chassis.isInMotion();seen|=moving;
        if(!moving&&pros::millis()-started>=100u){returned=true;break;}
        pros::delay(10);
    }
    motion_log::finish();robot::finish_autonomous();
    telemetry::printf("TEST END name=%s native_return=%d motion_seen=%d; physical endpoint measurement required\n",menu::name(chosen),int(returned),int(seen));
}
void run_selected() {
    if constexpr(robot::test_menu::enabled){run_powered_test_menu();return;}
    if constexpr(robot::pinnacle::config::calibration_only){telemetry::printf("CAL ONLY: powered autonomous disabled\n");return;}
    if(selected==Test::pinnacle_offline){robot::pinnacle::runConfigured();return;}
    if(passive_offset_mode()){telemetry::printf("PASSIVE ONLY: motion dispatch rejected\n");return;}
    // Only the ordinary fixed diagnostic build selects the new authoring file.
    if constexpr(VALKYRIE_AUTON_COMMAND_INTERFACE==2 && VALKYRIE_PINNACLE_CALIBRATION_MODE==0 && diagnostic_case<6){
        if(competition_autons::run())return;
    }
    if(selected==Test::pinnacle_commands){pinnacle_commands();return;}
    if(selected==Test::pinnacle_v3){pinnacle_v3();return;}
    if(selected==Test::pinnacle_calibration){pinnacle_calibration();return;}
    if(selected==Test::pinnacle_optimized||selected==Test::pinnacle_skills||selected==Test::pinnacle_second_score){pinnacle_optimized();return;}
    if(selected==Test::powered_diagnostics){if constexpr(diagnostic_case>=6)offset_calibration();else powered_diagnostics();return;}
    if(selected==Test::lift_drive_overlap){robot::auton::runLiftDriveOverlapDiagnostic();return;}
    if(selected==Test::stationary_preload){robot::run_stationary_preload_test(211.73,82.27);return;}
    if(selected==Test::school_preload){
        constexpr robot::PinnacleRoute school{
            {0.0f,0.0f,1000,60},
            {270.64f,1800,65},
            {-3.728f,14.872f,3000,55},
            {270.64f,1200,50},
            126.47,
            {270.64f,1200,50},
            {-3.728f,14.872f,3500,55}
        };
        robot::run_school_preload(school,0.0);return;
    }
    if(selected==Test::lift_timing){robot::run_lift_timing_test();return;}
    if(selected==Test::pinnacle){pinnacle();return;}
    const bool low=selected==Test::low_power_short;
    if(low&&!supervised_low_power_acknowledged){
        telemetry::printf("AUTON BLOCK: supervised low-power approval absent\n");return;
    }
    // Normal tests have no artificial approval flag; actual health and mode checks remain.
    if(!robot::begin_autonomous(low)){telemetry::printf("AUTON BLOCK: %s\n",robot::stop_reason());return;}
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
    case Test::pinnacle_commands:break;
    case Test::pinnacle_v3:break;
    case Test::pinnacle_calibration:break;
    case Test::pinnacle_optimized:break;
    case Test::pinnacle_skills:break;
    case Test::pinnacle_second_score:break;
    case Test::lift_drive_overlap:break;
    case Test::stationary_preload:break;
    case Test::school_preload:break;
    case Test::lift_timing:break;
    case Test::powered_diagnostics:break;
    }
    chassis.waitUntilDone(); // Only the end of the routine, not between moves.
    motion_log::finish();
    robot::finish_autonomous();
}
}

// PINNACLE 2026 — EDIT HERE after physical calibration and JerryIO design.
namespace robot::pinnacle {
Plan authoredPlan(){
 if constexpr(config::override_route!=config::OverrideRoute::legacy)return robot::override_routes::selectedPlan();
 using namespace author;
 // Keep arrays static: stages contain pointers to surveyed paths and regions.
 // No fictitious waypoints. Author explicit straight(), boomerang(), lift(),
 // score(), collectionOpen(), close(), loaderHandoff(), wallCheckpoint(), dock().
 static constexpr std::array<Stage,0> route{};
 auto plan=config::plan;
 plan.stages=route.data();plan.count=route.size();
 return plan;
}
}











