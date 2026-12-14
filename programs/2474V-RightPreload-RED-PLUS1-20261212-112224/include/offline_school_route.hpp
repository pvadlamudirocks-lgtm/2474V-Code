#pragma once
#include "simple_auton.hpp"
#include "telemetry_queue.hpp"
#include "offline_school_settings.hpp"
namespace offline_school {
using robot::auton::Pose;
using robot::auton::Routine;
inline void route(Routine& r) {
    const auto budget=[](unsigned normal,unsigned practice){return budget_ms==60000?practice:normal;};
    const auto checkpoint=[](unsigned n,const char* name){
        if(stage!=n)return false;
        telemetry::printf("OFFLINE CHECKPOINT %u %s: route ending; switch to DRIVER after SIMPLE END; R2 records correction\n",n,name);
        return true;
    };
    const auto pose=[&](Pose p){return r.moveToPose(p.x,p.y,p.heading,budget(2800,4000),{.lead=.25f,.maxSpeed=pickup_speed})&&r.verifyPose(p);};
    const auto retreat=[&](Pose p,unsigned ms){return r.moveToPoint(p.x,p.y,ms,{.forwards=false,.maxSpeed=retreat_speed})&&r.verifyRetreatTransit(p);};
    const auto face=[&](Pose p){return r.turnToHeading(p.heading,budget(1600,2500),{.maxSpeed=turn_speed});};
    const auto lower=[&](double z){return r.liftTo(z,budget(2200,3500))&&r.waitForLift();};
    const auto release=[&](Pose p,double z){return r.openClaw(p,z)&&r.delay(120);};
    const auto close=[&](){return r.closeClaw()&&r.delay(120);};
    telemetry::printf("OFFLINE SCHOOL stage=%u budget=%u; UNLOADED supervised switch only\n",stage,budget_ms);
    if(!r.moveToPoint(exitStart.x,exitStart.y,budget(1200,2000),{.maxSpeed=pickup_speed})||!r.verifyPose(exitStart))return;
    if(!r.liftTo(preload_clearance,budget(1800,2800)))return;
            // T66_MEASURED_PRELOAD

    telemetry::printf("T66 FACE STAGING\n");

    if(!r.turnToHeading(
        303.7f,budget(1200,2000),
        {.maxSpeed=turn_speed}
    ))return;

    telemetry::printf("T66 DRIVE STAGING\n");

    if(!r.moveToPoint(
        staging.x,staging.y,
        budget(1800,2800),
        {.maxSpeed=55.f}
    ))return;

    telemetry::printf("T66 FACE PRELOAD\n");

    if(!r.turnToHeading(
        staging.heading,budget(1200,2000),
        {.maxSpeed=turn_speed}
    ))return;

    if(!r.verifyPose(staging))return;
    if(!r.waitForLift())return;

    telemetry::printf("T66 FINAL PRELOAD APPROACH\n");

        // T67_NATIVE_PRELOAD
    telemetry::printf("T67 NATIVE PRELOAD APPROACH\n");

    if(!r.moveToPoint(
        preload.x,preload.y,
        budget(1400,2000),
        {.maxSpeed=40.f}
    ))return;

    if(!r.verifyPose(preload))return;

    if(!lower(preload_score))return;

    if(checkpoint(1,"PRELOAD RELEASE ALIGNMENT"))return;
    if(!release(preload,preload_score)||!retreat(retreatPreload,budget(2200,3200)))return;
    telemetry::printf("OFFLINE PRELOAD COMPLETE\n");
    if(stage==7)return;
    if(!lower(pickup1_height)||!pose(pickup1))return;
    if(checkpoint(2,"STACK1 PICKUP ALIGNMENT"))return;
    if(!close()||!r.liftTo(stack1_clearance,budget(2200,3500))||!r.waitForLift()||!face(score1))return;
    if(!r.finalApproach(score1,budget(1800,3000),10.5f)||!lower(stack1_score))return;
    if(checkpoint(3,"STACK1 RELEASE ALIGNMENT"))return;
    if(!release(score1,stack1_score)||!retreat(retreat1,budget(1500,2500)))return;
    telemetry::printf("OFFLINE STACK1 COMPLETE\n");
    if(stage==8)return;
    if(!lower(pickup2_height)||!pose(pickup2))return;
    if(checkpoint(4,"STACK2 PICKUP ALIGNMENT"))return;
    if(!close()||!r.liftTo(stack2_clearance,4000)||!r.waitForLift()||!face(score2))return;
    if(!r.finalApproach(score2,budget(1800,3000),10.5f)||!lower(stack2_score))return;
    if(checkpoint(5,"STACK2 RELEASE ALIGNMENT"))return;
    if(!release(score2,stack2_score))return;
    telemetry::printf("OFFLINE STACK2 RELEASE COMPLETE\n");
    if(!retreat(finish,budget(1500,2500)))return;
    telemetry::printf("OFFLINE SCHOOL FULL COMPLETE\n");
}
inline bool dispatch(){
    if(!enabled)return false;
    robot::auton::runPractice("SCHOOL_OFFLINE",Pose{},budget_ms,route,true);
    return true;
}
}
