#pragma once

#include "simple_auton.hpp"
#include "telemetry_queue.hpp"
#include "offline_school_settings.hpp"
#include <cmath>

namespace t62_school {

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

inline bool checkpoint(unsigned n,const char* name) {
    if(stage!=n)return false;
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

inline void route(Routine& r) {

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

    telemetry::printf("T75 WALL EXIT\n");

    if(!r.moveToPoint(
        exitStart.x,exitStart.y,1200,{.maxSpeed=65.f}
    ))return;

    if(!r.verifyPose(exitStart))return;

    if(!r.liftTo(preload_clearance,4000))return;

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

    if(!r.verifyPose(staging))return;
    if(!r.waitForLift())return;

    telemetry::printf("T75 FINAL PRELOAD APPROACH\n");

    if(!r.moveToPoint(preload.x,preload.y,1800,{.forwards=true,.maxSpeed=35.f}))return;
    if(!r.verifyPose(preload))return;

    telemetry::printf("T75 PRELOAD ALIGNED\n");

    /* Stage 1 stops at the existing checkpoint after descent. */

    if(!r.liftTo(preload_score,2500))return;
    if(!r.waitForLift())return;

    if(checkpoint(1,"PRELOAD RELEASE ALIGNMENT"))return;

    if(!r.openClaw(preload,preload_score))return;
    if(!r.delay(120))return;

    if(!retreat(r,retreatPreload,1800,65.f))return;

    telemetry::printf("T75 PRELOAD COMPLETE\n");

    // RIGHT STACK FULL V1 - separate Slot 7. Preload unchanged.
    {
        const Pose right_pickup{19.981f,31.805f,32.670f};
        const Pose right_score{19.783f,22.385f,162.960f};
        const Pose right_pickup_stage=behind(right_pickup,6.f);
        const Pose right_goal_stage=behind(right_score,6.f);
        telemetry::printf("RIGHT STACK1 FULL BEGIN\n");
        if(!r.liftTo(pickup1_height,4000))return;
        if(!r.waitForLift())return;
        if(!r.turnToHeading(headingTo(retreatPreload,right_pickup_stage),1800,{.maxSpeed=65}))return;
        if(!r.moveToPoint(right_pickup_stage.x,right_pickup_stage.y,2200,{.forwards=true,.maxSpeed=45.f}))return;
        if(!r.prepareStackPickup(right_pickup_stage,right_pickup))return;
        if(!r.waitForLift()||!r.verifyPose(right_pickup))return;
        telemetry::printf("RIGHT STACK1 PICKUP VERIFIED\n");
        if(!r.closeClaw()||!r.delay(120))return;
        telemetry::printf("RIGHT STACK1 CLAMPED\n");
        if(!r.liftTo(stack1_clearance,3500)||!r.waitForLift())return;
        telemetry::printf("RIGHT STACK1 CLEARANCE READY\n");
        if(!r.turnToHeading(headingTo(right_pickup,right_goal_stage),2200,{.maxSpeed=65}))return;
        if(!r.moveToPoint(right_goal_stage.x,right_goal_stage.y,2200,{.forwards=true,.maxSpeed=40.f}))return;
        if(!r.turnToHeading(right_score.heading,1800,{.maxSpeed=55}))return;
        if(!r.verifyPose(right_goal_stage)||!r.waitForLift())return;
        telemetry::printf("RIGHT STACK1 FINAL GOAL APPROACH\n");
        if(!r.moveToPoint(right_score.x,right_score.y,1800,{.forwards=true,.maxSpeed=25.f}))return;
        if(!r.verifyPose(right_score)||!r.waitForLift())return;
        if(!r.liftTo(stack1_score,3000)||!r.waitForLift()||!r.verifyPose(right_score))return;
        if(!r.openClaw(right_score,stack1_score)||!r.delay(120))return;
        telemetry::printf("RIGHT STACK1 SCORE COMPLETE - STOP AT GOAL FOR DRIVER R2\n");
        return;
    }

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

    if(checkpoint(2,"STACK1 CLAMP COMPLETE"))return;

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

    if(checkpoint(4,"STACK2 PICKUP ALIGNMENT"))return;

    if(!r.closeClaw())return;
    if(!r.delay(120))return;

    if(!r.liftTo(stack2_clearance,4000))return;
    if(!r.waitForLift())return;

    if(!scoreApproach(r,pickup2,score2,55.f,2400))return;

    if(!r.liftTo(stack2_score,3000))return;
    if(!r.waitForLift())return;

    if(checkpoint(5,"STACK2 RELEASE ALIGNMENT"))return;

    if(!r.openClaw(score2,stack2_score))return;
    if(!r.delay(120))return;

    telemetry::printf("T75 STACK2 COMPLETE\n");

    if(!retreat(r,finish,2000,55.f))return;

    telemetry::printf("T75 FULL ROUTE COMPLETE\n");
}

inline bool dispatch() {
    if(!enabled)return false;

    robot::auton::runPractice(
        "SCHOOL_T81",Pose{},budget_ms,route,true
    );

    return true;
}

}