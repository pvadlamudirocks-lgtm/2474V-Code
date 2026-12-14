#include "t62_school_route.hpp"
#include "offline_school_route.hpp"
#include "simple_auton.hpp"
#include "telemetry_queue.hpp"

// Auto1 V3: local R2 coordinates in inches, heading clockwise in degrees.
// Supervised unloaded clear-space practice only. Start at original P0/home.
namespace competition_autons {
using robot::auton::Routine;
using robot::auton::Pose;
// EDIT THESE THREE SETTINGS for supervised practice. Defaults preserve V3.6 Auto1.
enum class Route { diagnostics, auto1, auto2, skills, development, home_lift_test, home_preload_test };
constexpr Route selected = Route::home_preload_test;
constexpr unsigned auto1_stop_after = 1; // 1=preload+retreat; 2=through stack1; 3=full
constexpr unsigned auto1_practice_budget_ms = 60000;
static_assert(auto1_stop_after >= 1 && auto1_stop_after <= 3);
static_assert(auto1_practice_budget_ms == 15000 || auto1_practice_budget_ms == 60000);
constexpr Pose development_start{}; // physically align here before enabling
constexpr unsigned development_budget_ms = 60000; // supervised switch-only, NOT match timing

constexpr bool auto1_authored=true, auto2_authored=false, skills_authored=false;
constexpr Pose auto1_start{}, auto2_start{}, skills_start{};

constexpr double stack2RecordedClearance = 503.43;
// Extended range for supervised unloaded practice; physical clearance remains unqualified.
constexpr double stack2TargetHeight = stack2RecordedClearance;
static_assert(stack2TargetHeight > 400 && stack2TargetHeight <= 510);

void auto1(Routine& r) {
    // Larger maximums ONLY during a 60-second switch-only session. No added dwell.
    constexpr bool extended=auto1_practice_budget_ms==60000;
    constexpr auto budget=[](unsigned normal,unsigned practice){return extended?practice:normal;};
    constexpr float speed=65.f, transitSpeed=80.f;
    constexpr int turnSpeed=65;
    constexpr double home=0., preloadHeight=139.74, stack1Height=281.07;
    constexpr Pose exitStart{0.f,4.5f,0.f}; // retained initial wall clearance
    constexpr Pose preload{15.376f,13.311f,91.50f}; // manually corrected scoring pose Dec 9
    constexpr Pose staging{10.378f,13.442f,91.50f}; // five inches behind corrected score
    constexpr Pose retreatPreload{-.185f,12.475f,86.92f}; // R2 #3 XY; recalculated reverse heading
    // R2 #3 heading 46.62 is the departure direction; combine turn into pickup.
    constexpr Pose pickup1{19.821f,29.475f,42.09f}; // R2 #4 before clamp
    constexpr Pose score1{23.382f,20.915f,157.23f}; // R2 #7, NOT #6 overshoot
    constexpr Pose retreat1{21.253f,25.986f,157.23f}; // proposed 5.5 in straight reverse, unmeasured
    constexpr Pose pickup2{41.245f,16.341f,121.23f}; // R2 #8 before clamp
    constexpr Pose score2{32.828f,14.137f,254.78f}; // R2 #11
    constexpr Pose finish{36.691f,15.174f,254.69f}; // stationary sample after release
    const auto check=[&](Pose p){return r.verifyPose(p);};
    const auto pose=[&](Pose p,float lead,unsigned ms,float cap){
        return r.moveToPose(p.x,p.y,p.heading,ms,{.lead=lead,.maxSpeed=cap}) && check(p);
    };
    const auto reverse=[&](Pose p,unsigned ms){
        return r.moveToPoint(p.x,p.y,ms,{.forwards=false,.maxSpeed=transitSpeed}) && r.verifyRetreatTransit(p);
    };
    const auto release=[&](Pose p){return r.liftTo(home,budget(2200,3500))&&r.openClaw(p,home)&&r.delay(120);};
    const auto collect=[&](Pose p){return pose(p,.25f,budget(2800,4000),speed)&&r.closeClaw()&&r.delay(120);};
    const auto face=[&](Pose p){return r.turnToHeading(p.heading,budget(1600,2500),{.maxSpeed=turnSpeed});};

    telemetry::printf("AUTO1 V3.8 PRELOAD START; supervised unloaded only; stage_limit=%u budget=%u\n",auto1_stop_after,auto1_practice_budget_ms);
    // Toggle automatically handled by runPractice. Wall exit before raising/turning.
    if(!r.moveToPoint(exitStart.x,exitStart.y,budget(1200,2000),{.maxSpeed=speed})||!check(exitStart))return;
    if(!r.liftTo(preloadHeight,budget(1800,2800)))return;
    // Same bounded writer through curve and final line; stop only at score.
    if(!r.rollingApproach(exitStart,staging,preload,budget(3500,5000))||!release(preload)||!reverse(retreatPreload,budget(2200,3200)))return;
    telemetry::printf("AUTO1 V3.8 PRELOAD RETREAT COMPLETE\n");
    if(auto1_stop_after==1)return;

    telemetry::printf("AUTO1 V3.8 STACK1 START\n");
    if(!collect(pickup1))return;
    // Raise before rotating: held-stack clearance is not yet physically qualified.
    if(!r.liftTo(stack1Height,budget(2200,3500))||!r.waitForLift()||!face(score1))return;
    // 9.27 in nominal line: opt-in extended range, same output/corridor/arrival bounds.
    if(!r.finalApproach(score1,budget(1800,3000),10.5f)||!release(score1)||!reverse(retreat1,budget(1500,2500)))return;
    telemetry::printf("AUTO1 V3.8 STACK1 RETREAT COMPLETE\n");
    if(auto1_stop_after==2)return;

    telemetry::printf("AUTO1 V3.8 STACK2 START\n");
    if(!collect(pickup2))return;
    if(!r.liftTo(stack2TargetHeight,4000)||!r.waitForLift()||!face(score2))return;
    if(!r.finalApproach(score2,budget(1800,3000),10.5f)||!release(score2)||!reverse(finish,budget(1500,2500)))return;
    telemetry::printf("AUTO1 V3.8 FULL RETREAT COMPLETE\n");
}
void auto2(Routine& r){(void)r;}
void skills(Routine& r){(void)r;}
// Separate scratch routine for isolated, unloaded open-space experiments.
// Ordinary native movements already log actual endpoint; an exact waypoint check
// is OPTIONAL for non-contact transit. Always check return values. Keep explicit
// pose checks for wall departure, pickup and any contact-sensitive approach.
void development(Routine& r){
    telemetry::printf("DEVELOPMENT SCRATCH: supervised unloaded only; automatic Toggle enabled\n");
    (void)r;
    // Examples ONLY; uncomment/edit after confirming clear space. Default no drive.
    // if(!r.moveToPoint(0,12,2000,{.maxSpeed=40}))return;
    // if(!r.turnToHeading(90,1800,{.maxSpeed=40}))return;
    // if(!r.moveToPose(12,12,90,2500,{.lead=.2f,.maxSpeed=40}))return;
    // if(!r.liftTo(139.74,1800)||!r.waitForLift())return;
    // if(!r.liftTo(0,2200)||!r.waitForLift())return;
}
// Dec 11 home data, independent of the school route. Positions are provisional
// unloaded R2 references. Never command the recorded negative preload height.
namespace home_profile {
constexpr Pose start{}, preload{-14.266f,11.569f,298.08f};
constexpr Pose pickup1{-20.409f,31.310f,336.52f}, pickup2{-39.843f,20.624f,241.26f};
constexpr Pose shared_score{-23.355f,23.833f,186.08f};
constexpr double preload_clearance=119.79, preload_score=0.0;
constexpr double stack1_clearance=198.37, stack1_score=124.81;
constexpr double stack2_clearance=403.95, stack2_score=305.16;
}
// First physical speed qualification: empty lift, no drive or claw commands.
// Existing automatic Toggle startup remains enabled. No game elements nearby.
void homeLiftTest(Routine& r){
    telemetry::printf("V4 HOME LIFT T1 START: EMPTY, NO DRIVE/CLAW; fast trial\n");
    if(!r.waitForLift())return;
    telemetry::printf("V4 HOME LIFT T1 RAISE target=119.79\n");
    if(!r.liftTo(home_profile::preload_clearance,4000)||!r.waitForLift())return;
    telemetry::printf("V4 HOME LIFT T1 RAISE SETTLED\n");
    if(!r.delay(150))return;
    telemetry::printf("V4 HOME LIFT T1 LOWER target=0.00\n");
    if(!r.liftTo(home_profile::preload_score,4000)||!r.waitForLift())return;
    telemetry::printf("V4 HOME LIFT T1 LOWER SETTLED\n");
    if(!r.delay(200))return;
    telemetry::printf("V4 HOME LIFT T1 COMPLETE; physical qualification required\n");
}
void homePreloadTest(Routine& r){
    using namespace home_profile;

    constexpr Pose retreat{
        -9.413f,8.980f,298.08f
    };

    telemetry::printf("V4 HOME T4 PRELOAD START\n");

    if(!r.waitForLift())return;
    if(!r.liftTo(preload_clearance,4000))return;

    if(!r.moveToPose(
        preload.x,
        preload.y,
        preload.heading,
        1800,
        {.lead=.25f,.maxSpeed=60.f}
    ))return;

    if(!r.verifyPose(preload))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T4 PRELOAD ALIGNED\n");

    if(!r.liftTo(preload_score,2500))return;
    if(!r.waitForLift())return;
    if(!r.openClaw(preload,preload_score))return;
    if(!r.delay(120))return;

    telemetry::printf("V4 HOME T4 RETREAT START\n");

    if(!r.moveToPoint(
        retreat.x,
        retreat.y,
        1600,
        {.forwards=false,.maxSpeed=65.f}
    ))return;

    if(!r.verifyRetreatTransit(retreat))return;

    telemetry::printf("V4 HOME T4 PRELOAD COMPLETE\n");
    telemetry::printf("V4 HOME T4 STACK1 PICKUP START\n");

    if(!r.moveToPose(
        pickup1.x,
        pickup1.y,
        pickup1.heading,
        2600,
        {.lead=.25f,.maxSpeed=70.f}
    ))return;

    if(!r.waitForLift())return;

    if(!r.verifyPose(pickup1))return;

    telemetry::printf("V4 HOME T5 STACK1 PICKUP VERIFIED\n");

    if(!r.closeClaw())return;
    if(!r.delay(120))return;

    telemetry::printf("V4 HOME T5 STACK1 RAISE\n");

    if(!r.liftTo(stack1_clearance,3500))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T5 STACK1 SCORE APPROACH\n");

    // T5.3: face staging before forward translation.
    constexpr Pose score_stage{
        -22.931f,27.811f,186.08f
    };

    telemetry::printf("V4 HOME T53 FACE STAGING\n");

    if(!r.turnToHeading(
        210.f,
        1800,
        {.maxSpeed=65}
    ))return;

    telemetry::printf("V4 HOME T53 DRIVE STAGING\n");

    if(!r.moveToPoint(
        score_stage.x,
        score_stage.y,
        1800,
        {.forwards=true,.maxSpeed=45.f}
    ))return;

    telemetry::printf("V4 HOME T53 FACE SCORE\n");

    if(!r.turnToHeading(
        shared_score.heading,
        1200,
        {.maxSpeed=45}
    ))return;

    if(!r.verifyPose(score_stage))return;

    telemetry::printf("V4 HOME T53 STAGING VERIFIED\n");

    if(!r.finalApproach(shared_score,2200))return;

    if(!r.verifyPose(shared_score))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T5 STACK1 SCORE ALIGNED\n");

    if(!r.liftTo(stack1_score,2500))return;
    if(!r.waitForLift())return;

    if(!r.openClaw(shared_score,stack1_score))return;
    if(!r.delay(120))return;

    telemetry::printf("V4 HOME T5 STACK1 COMPLETE\n");
    // T6: complete both stacks in unloaded practice.
    constexpr Pose stack_retreat{
        -22.772f,29.302f,186.08f
    };

    telemetry::printf("V4 HOME T6 STACK1 RETREAT\n");

    if(!r.moveToPoint(
        stack_retreat.x,
        stack_retreat.y,
        2000,
        {.forwards=false,.maxSpeed=60.f}
    ))return;

    if(!r.verifyRetreatTransit(stack_retreat))return;

    telemetry::printf("V4 HOME T6 LOWER FOR STACK2\n");

    if(!r.liftTo(0.0,4000))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T6 STACK2 PICKUP\n");

    if(!r.moveToPose(
        pickup2.x,
        pickup2.y,
        pickup2.heading,
        2800,
        {.lead=.25f,.maxSpeed=65.f}
    ))return;

    if(!r.verifyPose(pickup2))return;
    if(!r.waitForLift())return;
    if(!r.closeClaw())return;
    if(!r.delay(120))return;

    telemetry::printf("V4 HOME T6 STACK2 PICKUP VERIFIED\n");

    if(!r.liftTo(stack2_clearance,4000))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T6 STACK2 CLEARANCE VERIFIED\n");

    if(!r.turnToHeading(
        67.f,
        2200,
        {.maxSpeed=60}
    ))return;

    if(!r.moveToPoint(
        score_stage.x,
        score_stage.y,
        2400,
        {.forwards=true,.maxSpeed=55.f}
    ))return;

    if(!r.turnToHeading(
        shared_score.heading,
        2000,
        {.maxSpeed=55}
    ))return;

    if(!r.verifyPose(score_stage))return;

    telemetry::printf("V4 HOME T6 STACK2 STAGING VERIFIED\n");

    if(!r.finalApproach(shared_score,2200))return;
    if(!r.verifyPose(shared_score))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T6 STACK2 SCORE ALIGNED\n");

    if(!r.liftTo(stack2_score,3000))return;
    if(!r.waitForLift())return;
    if(!r.openClaw(shared_score,stack2_score))return;
    if(!r.delay(120))return;

    telemetry::printf("V4 HOME T6 STACK2 RELEASE COMPLETE\n");

    if(!r.moveToPoint(
        stack_retreat.x,
        stack_retreat.y,
        2000,
        {.forwards=false,.maxSpeed=55.f}
    ))return;

    if(!r.verifyRetreatTransit(stack_retreat))return;

    telemetry::printf("V4 HOME T6 FULL ROUTE COMPLETE\n");
}


constexpr bool isolated_stack2_test=false;

void homeStack2Isolated(Routine& r){
    using namespace home_profile;

    constexpr Pose score_stage{
        -22.931f,27.811f,186.08f
    };

    constexpr Pose stack_retreat{
        -22.772f,29.302f,186.08f
    };

    telemetry::printf("T63 ISOLATED STACK2 START\n");
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T6 LOWER FOR STACK2\n");

    if(!r.liftTo(0.0,4000))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T6 STACK2 PICKUP\n");

    if(!r.moveToPose(
        pickup2.x,
        pickup2.y,
        pickup2.heading,
        2800,
        {.lead=.25f,.maxSpeed=65.f}
    ))return;

    if(!r.verifyPose(pickup2))return;
    if(!r.waitForLift())return;
    if(!r.closeClaw())return;
    if(!r.delay(120))return;

    telemetry::printf("V4 HOME T6 STACK2 PICKUP VERIFIED\n");

    if(!r.liftTo(stack2_clearance,4000))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T6 STACK2 CLEARANCE VERIFIED\n");

    if(!r.turnToHeading(
        67.f,
        2200,
        {.maxSpeed=60}
    ))return;

    if(!r.moveToPoint(
        score_stage.x,
        score_stage.y,
        2400,
        {.forwards=true,.maxSpeed=55.f}
    ))return;

    if(!r.turnToHeading(
        shared_score.heading,
        2000,
        {.maxSpeed=55}
    ))return;

    if(!r.verifyPose(score_stage))return;

    telemetry::printf("V4 HOME T6 STACK2 STAGING VERIFIED\n");

    if(!r.finalApproach(shared_score,2200))return;
    if(!r.verifyPose(shared_score))return;
    if(!r.waitForLift())return;

    telemetry::printf("V4 HOME T6 STACK2 SCORE ALIGNED\n");

    if(!r.liftTo(stack2_score,3000))return;
    if(!r.waitForLift())return;
    if(!r.openClaw(shared_score,stack2_score))return;
    if(!r.delay(120))return;

    telemetry::printf("V4 HOME T6 STACK2 RELEASE COMPLETE\n");

    if(!r.moveToPoint(
        stack_retreat.x,
        stack_retreat.y,
        2000,
        {.forwards=false,.maxSpeed=55.f}
    ))return;

    if(!r.verifyRetreatTransit(stack_retreat))return;

    telemetry::printf("V4 HOME T6 FULL ROUTE COMPLETE\n");
}

bool run(){
    if(t62_school::dispatch())return true;
    if(selected==Route::home_preload_test){
        robot::auton::runPractice(
            isolated_stack2_test?"HOME_STACK2_T63":"HOME_FULL_T62",
            isolated_stack2_test
                ?Pose{-22.772f,29.302f,186.08f}
                :home_profile::start,
            60000,
            isolated_stack2_test
                ?homeStack2Isolated
                :homePreloadTest,
            true
        );
        return true;
    }

    if(selected==Route::home_lift_test){
        robot::auton::runPractice("HOME_LIFT_T1",home_profile::start,60000,homeLiftTest,true);
        return true;
    }
    if(selected==Route::development){
        robot::auton::runPractice("DEVELOPMENT",development_start,development_budget_ms,development);
        return true;
    }
    if(selected==Route::diagnostics)return false;
    const bool authored=selected==Route::auto1?auto1_authored:selected==Route::auto2?auto2_authored:skills_authored;
    if(!authored){telemetry::printf("AUTON BLOCK: selected route not authored; no movement\n");return true;}
    if(selected==Route::auto1)robot::auton::runPractice("AUTO1",auto1_start,auto1_practice_budget_ms,auto1);
    else if(selected==Route::auto2)robot::auton::runPractice("AUTO2",auto2_start,15000,auto2);
    else robot::auton::runPractice("SKILLS",skills_start,60000,skills);
    return true;
}
}
