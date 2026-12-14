#pragma once

#include "simple_auton.hpp"
#include "telemetry_queue.hpp"
#include "offline_school_settings.hpp"
#include <cmath>

#ifndef VALKYRIE_PRELOAD_VARIANT
#define VALKYRIE_PRELOAD_VARIANT 0
#endif
static_assert(VALKYRIE_PRELOAD_VARIANT>=0&&VALKYRIE_PRELOAD_VARIANT<=2,"0=segmented fallback, 1=continuous candidate, 2=archived B2B4 diagnostic");
namespace t62_school {
inline constexpr unsigned preload_variant=VALKYRIE_PRELOAD_VARIANT;

using robot::auton::Routine;
using robot::auton::Pose;
using namespace offline_school;

// T75: Adapt the full T62 movement sequence.
// Preserve measured school anchors.
// Later stages require physical geometry qualification.
constexpr bool stack_geometry_qualified=false;

inline Pose behind(Pose p,float distance) {
    const float a=p.heading*0.01745329252f;
    return Pose{
        p.x-distance*std::sin(a),
        p.y-distance*std::cos(a),
        p.heading
    };
}

inline float headingTo(Pose from,Pose to) {
    float h=std::atan2(to.x-from.x,to.y-from.y)
        *57.29577951f;
    return h<0.f?h+360.f:h;
}

inline bool checkpoint(unsigned active_stage,unsigned n,const char* name) {
    if(active_stage!=n)return false;
    telemetry::printf(
        "T75 CHECKPOINT %u %s\n",n,name
    );
    return true;
}

inline bool retreat(Routine& r,Pose p,unsigned ms,float speed) {
    return r.moveToPoint(
        p.x,p.y,ms,
        {.forwards=false,.maxSpeed=speed}
    )&&r.verifyRetreatTransit(p);
}

// T53/T62 scoring technique retained.
inline bool scoreApproach(
    Routine& r,Pose pickup,Pose score,
    float speed,unsigned timeout
) {
    const Pose score_stage=behind(score,4.f);

    telemetry::printf("T75 FACE SCORE STAGING\n");

    if(!r.turnToHeading(
        headingTo(pickup,score_stage),
        2200,{.maxSpeed=65}
    ))return false;

    telemetry::printf("T75 DRIVE SCORE STAGING\n");

    if(!r.moveToPoint(
        score_stage.x,score_stage.y,
        timeout,
        {.forwards=true,.maxSpeed=speed}
    ))return false;

    if(!r.turnToHeading(
        score.heading,1800,
        {.maxSpeed=45}
    ))return false;

    if(!r.verifyPose(score_stage))return false;

    telemetry::printf("T75 SCORE STAGING VERIFIED\n");

    return r.finalApproach(score,2200)
        &&r.verifyPose(score)
        &&r.waitForLift();
}

inline void routeStage(Routine& r,unsigned stage) {

    // Prevent unqualified stack geometry from executing.
    if(stage!=1&&stage!=2&&stage!=3&&stage!=7&&!stack_geometry_qualified) {
        telemetry::printf(
            "T75 BLOCK: remaining school geometry unqualified\n"
        );
        return;
    }

    telemetry::printf(
        "T75 FRESH SCHOOL T62 PATHING stage=%u budget=%u\n",
        stage,budget_ms
    );

    // ==========================================
    // PRELOAD
    // ==========================================

    if(!r.waitForLift())return;

        // T75_FRESH_SCHOOL

    if(preload_variant==1){
        telemetry::printf("SIMPLE B2B CONTINUOUS CANDIDATE; physical qualification pending\n");
        if(!r.fastPreload(Pose{},exitStart,staging,preload,preload_clearance,3500))return;
    }else{
    telemetry::printf("T75 WALL EXIT\n");

    if(!r.moveToPoint(
        exitStart.x,exitStart.y,1200,{.maxSpeed=65.f}
    ))return;

    if(!r.verifyPose(exitStart))return;

    if(!r.liftTo(preload_clearance,4000))return;

    if(stage==3&&preload_variant==2) {

        telemetry::printf("B2B4 WIDER CURVED PRELOAD TRANSIT\n");

        if(!r.moveToPose(
            staging.x,
            staging.y,
            staging.heading,
            2600,
            {
                .forwards=true,
                .lead=.60f,
                .maxSpeed=65.f,
                .minSpeed=20.f,
                .earlyExitRange=.35f
            }
        ))return;

        telemetry::printf("B2B2 CURVED STAGING ARRIVAL\n");

    } else {

        telemetry::printf("T75 FACE PRELOAD STAGING\n");

        if(!r.turnToHeading(
            headingTo(exitStart,staging),
            1800,{.maxSpeed=65}
        ))return;

        telemetry::printf("T75 DRIVE PRELOAD STAGING\n");

        if(!r.moveToPoint(
            staging.x,staging.y,1700,{.maxSpeed=55.f}
        ))return;

        if(!r.turnToHeading(
            staging.heading,1800,{.maxSpeed=55}
        ))return;
    }


    if(!r.verifyTransit(staging,false))return; // non-contact stand-off; final preload remains strict
    if(!r.waitForLift())return;

    telemetry::printf("T75 FINAL PRELOAD APPROACH\n");

    if(!r.moveToPoint(preload.x,preload.y,1800,{.forwards=true,.maxSpeed=35.f}))return;
    }
    if(!r.verifyPose(preload))return;

    telemetry::printf("T75 PRELOAD ALIGNED\n");

    /* Stage 1 stops at the existing checkpoint after descent. */

    if(!r.liftTo(preload_score,2500))return;
    if(!r.waitForLift())return;

    if(checkpoint(stage,1,"PRELOAD RELEASE ALIGNMENT"))return;

    if(!r.openClaw(preload,preload_score))return;
    if(!r.delay(120))return;

    if(!retreat(r,retreatPreload,1800,65.f))return;

    telemetry::printf("T75 PRELOAD COMPLETE\n");

    if(stage==7)return;

    // ==========================================
    // FIRST STACK - T62 sequence
    // ==========================================

    if(!r.liftTo(pickup1_height,4000))return;
    if(!r.waitForLift())return;

    const Pose pickup1_stage=behind(pickup1,6.f);
    telemetry::printf("T79 FACE STACK1 STAGING\n");
    if(!r.turnToHeading(headingTo(retreatPreload,pickup1_stage),1500,{.maxSpeed=55}))return;
    telemetry::printf("T79 DRIVE STACK1 STAGING\n");
    if(!r.moveToPoint(pickup1_stage.x,pickup1_stage.y,1700,{.forwards=true,.maxSpeed=40.f}))return;
    if(!r.prepareStackPickup(pickup1_stage,pickup1))return;

    if(!r.waitForLift())return;
    if(!r.verifyPose(pickup1))return;

    telemetry::printf("T79 STACK1 PICKUP VERIFIED\n");

    if(!r.closeClaw())return;
    if(!r.delay(120))return;

    telemetry::printf("T79 STACK1 CLAW CLOSED\n");

    if(checkpoint(stage,2,"STACK1 CLAMP COMPLETE"))return;

    if(!r.liftTo(stack1_clearance,3500))return;
    if(!r.waitForLift())return;

    telemetry::printf("T81 RETURN TO ALLIANCE GOAL\n");

    if(stage==3){
        const Pose goal_standoff=behind(Pose{-20.755f,20.332f,198.310f},6.f);

        telemetry::printf("T82 STACK1 CLEARANCE READY\n");
        if(!r.waitForLift())return;

        telemetry::printf("T82 FACE GOAL STAGING\n");

        if(!r.turnToHeading(
            headingTo(pickup1,goal_standoff),
            1800,
            {.maxSpeed=40}
        ))return;

        telemetry::printf("T82 DRIVE GOAL STAGING\n");

        if(!r.moveToPoint(
            goal_standoff.x,
            goal_standoff.y,
            1800,
            {.forwards=true,.maxSpeed=30.f}
        ))return;

        if(!r.turnToHeading(
            score1.heading,
            1200,
            {.maxSpeed=35}
        ))return;

        telemetry::printf("T83 GOAL STAGING REACHED\n");

        if(!r.waitForLift())return;

        // Align toward the corrected scoring location.

        if(!r.turnToHeading(
            headingTo(goal_standoff,score1),
            1200,
            {.maxSpeed=35}
        ))return;

        telemetry::printf("T83 FINAL SCORING APPROACH\n");

        if(!r.moveToPoint(
            score1.x,
            score1.y,
            1800,
            {.forwards=true,.maxSpeed=25.f}
        ))return;

        if(!r.verifyPose(score1))return;

        telemetry::printf("T83 SCORING POSE VERIFIED\n");

        // Lower to the newly recorded scoring height.

        if(!r.liftTo(stack1_score,3000))return;
        if(!r.waitForLift())return;
        if(!r.verifyPose(score1))return;

        telemetry::printf("T83 SCORING HEIGHT VERIFIED\n");

        // Release only after position and lift verification.

        if(!r.openClaw(score1,stack1_score))return;
        if(!r.delay(120))return;

        telemetry::printf("T83 STACK1 RELEASE COMPLETE\n");

        // Retreat slowly with the claw open.

        const Pose score_retreat=behind(score1,6.f);

        if(!r.moveToPoint(
            score_retreat.x,
            score_retreat.y,
            2000,
            {.forwards=false,.maxSpeed=30.f}
        ))return;

        if(!r.verifyRetreatTransit(score_retreat))return;

        telemetry::printf("T83 STACK1 FULL SCORE COMPLETE\n");

        return;
    }

    if(!scoreApproach(r,pickup1,score1,45.f,1800))return;

    if(stage==3){
        if(!r.verifyPose(score1))return;
        if(!r.waitForLift())return;

        telemetry::printf("T81 GOAL ALIGNMENT VERIFIED\n");

        if(!r.liftTo(stack1_score,2500))return;
        if(!r.waitForLift())return;

        telemetry::printf("T81 SCORING HEIGHT VERIFIED\n");

        if(!r.openClaw(score1,stack1_score))return;
        if(!r.delay(120))return;

        telemetry::printf("T81 DIRECT SCORE COMPLETE\n");
        return;
    }

    if(!r.liftTo(stack1_score,2500))return;
    if(!r.waitForLift())return;

    telemetry::printf("T81 STACK1 RELEASE ALIGNMENT VERIFIED\n");
    if(!r.openClaw(score1,stack1_score))return;
    if(!r.delay(120))return;
    telemetry::printf("T81 STACK1 RELEASE COMMAND COMPLETE\n");
    if(stage==3){
        telemetry::printf("T81 CHECKPOINT 3 STACK1 RELEASE COMPLETE - STOP\n");
        return;
    }

    telemetry::printf("T75 STACK1 COMPLETE\n");

    if(!retreat(r,retreat1,2000,60.f))return;

    if(stage==8)return;

    // ==========================================
    // SECOND STACK - T62 sequence
    // ==========================================

    if(!r.liftTo(pickup2_height,4000))return;
    if(!r.waitForLift())return;

    if(!r.moveToPose(
        pickup2.x,pickup2.y,pickup2.heading,
        2800,{.lead=.25f,.maxSpeed=65.f}
    ))return;

    if(!r.verifyPose(pickup2))return;
    if(!r.waitForLift())return;

    if(checkpoint(stage,4,"STACK2 PICKUP ALIGNMENT"))return;

    if(!r.closeClaw())return;
    if(!r.delay(120))return;

    if(!r.liftTo(stack2_clearance,4000))return;
    if(!r.waitForLift())return;

    if(!scoreApproach(r,pickup2,score2,55.f,2400))return;

    if(!r.liftTo(stack2_score,3000))return;
    if(!r.waitForLift())return;

    if(checkpoint(stage,5,"STACK2 RELEASE ALIGNMENT"))return;

    if(!r.openClaw(score2,stack2_score))return;
    if(!r.delay(120))return;

    telemetry::printf("T75 STACK2 COMPLETE\n");

    if(!retreat(r,finish,2000,55.f))return;

    telemetry::printf("T75 FULL ROUTE COMPLETE\n");
}

inline void preloadFallback(Routine& r){routeStage(r,7);}
inline void fastLinearOneStack(Routine& r){
    telemetry::printf("B2B6R2 FAST LINEAR ONE STACK\n");
    if(!r.waitForLift())return;
    if(!r.moveToPoint(exitStart.x,exitStart.y,900,
        {.maxSpeed=65.f,.minSpeed=20.f,.earlyExitRange=.35f}))return;
    if(!r.verifyTransit(exitStart,false))return;
    if(!r.liftTo(preload_clearance,4000))return;
    if(!r.turnToHeading(headingTo(exitStart,staging),1100,{.maxSpeed=85}))return;
    if(!r.moveToPoint(staging.x,staging.y,1300,
        {.maxSpeed=75.f,.minSpeed=20.f,.earlyExitRange=.45f}))return;
    if(!r.turnToHeading(staging.heading,1150,{.maxSpeed=80}))return;
    if(!r.verifyTransit(staging,false)||!r.waitForLift())return;
    telemetry::printf("B2B6R PRELOAD CONTACT APPROACH\n");
    if(!r.moveToPoint(preload.x,preload.y,1800,{.forwards=true,.maxSpeed=35.f}))return;
    if(!r.verifyPose(preload)||!r.liftTo(preload_score,2500)||!r.waitForLift())return;
    if(!r.openClaw(preload,preload_score)||!r.delay(120))return;
    telemetry::printf("B2B6R PRELOAD RELEASE\n");
    if(!retreat(r,retreatPreload,1250,65.f))return;
    // Only after verified goal retreat: lower the empty claw while turning and transiting.
    // prepareStackPickup and the explicit wait below still require home before contact.
    if(!r.liftTo(pickup1_height,4000))return;
    const Pose pickup1_stage=behind(pickup1,6.f);
    if(!r.turnToHeading(headingTo(retreatPreload,pickup1_stage),1100,{.maxSpeed=80}))return;
    if(!r.moveToPoint(pickup1_stage.x,pickup1_stage.y,1450,
        {.forwards=true,.maxSpeed=70.f,.minSpeed=20.f,.earlyExitRange=.45f}))return;
    if(!r.waitForLift()||!r.prepareStackPickup(pickup1_stage,pickup1))return;
    if(!r.waitForLift()||!r.verifyPose(pickup1))return;
    if(!r.closeClaw()||!r.delay(120))return;
    telemetry::printf("B2B6R STACK1 CLAMP\n");
    // Preserve the full loaded clearance gate BEFORE moving the stack.
    if(!r.liftTo(stack1_clearance,3500)||!r.waitForLift())return;
    const Pose goal_standoff=behind(Pose{-20.755f,20.332f,198.310f},6.f);
    if(!r.turnToHeading(headingTo(pickup1,goal_standoff),1450,{.maxSpeed=75}))return;
    if(!r.moveToPoint(goal_standoff.x,goal_standoff.y,1100,
        {.forwards=true,.maxSpeed=50.f,.minSpeed=20.f,.earlyExitRange=.35f}))return;
    // One alignment, followed by a stationary staging gate and strict final scoring.
    if(!r.turnToHeading(score1.heading,950,{.maxSpeed=55}))return;
    if(!r.verifyTransit(Pose{goal_standoff.x,goal_standoff.y,score1.heading},false)||!r.waitForLift())return;
    if(!r.moveToPoint(score1.x,score1.y,1800,{.forwards=true,.maxSpeed=25.f}))return;
    if(!r.verifyPose(score1)||!r.liftTo(stack1_score,3000)||!r.waitForLift()||!r.verifyPose(score1))return;
    if(!r.openClaw(score1,stack1_score)||!r.delay(120))return;
    telemetry::printf("B2B6R STACK1 RELEASE\n");
    const Pose score_retreat=behind(score1,6.f);
    if(!retreat(r,score_retreat,2000,30.f))return;
    telemetry::printf("B2B6R STACK1 COMPLETE\n");
}

inline void oneStackCandidate(Routine& r){
    if constexpr(preload_variant==0)fastLinearOneStack(r);
    else routeStage(r,3);
}
inline bool dispatch() {
    if(!enabled)return false;

    constexpr auto profile=robot::competition::selected;
    robot::auton::runCompetitionSession(profile,Pose{},
        profile==robot::competition::Profile::match_preload?preloadFallback:oneStackCandidate);

    return true;
}

}
