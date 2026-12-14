#pragma once
#include "simple_auton.hpp"
#include "skills18_settings.hpp"
#include "telemetry_queue.hpp"
namespace skills18 {
inline void run(robot::auton::Routine& r){
 telemetry::printf("SKILLS18 START: yellow preload / neutral goal\n");
 if(!r.waitForLift()||!r.closeClaw())return;
 if(!r.toggleFor(toggle_ms))return;
 telemetry::printf("SKILLS18 TOGGLE PULSE COMPLETE\n");
 // Clear overhead and arm sweep at starting mark before enabling.
 if(!r.liftTo(clearance,4000)||!r.waitForLift())return;
 const Pose stage=staging();
 const float bearing=float(std::atan2(stage.x-start.x,stage.y-start.y)*57.295779513);
 if(!r.turnToHeading(bearing,1200,{.maxSpeed=40}))return;
 if(!r.moveToPoint(stage.x,stage.y,5000,{.forwards=true,.maxSpeed=transit_speed}))return;
 if(!r.turnToHeading(goal.heading,1500,{.maxSpeed=40}))return;
 if(!r.verifyTransit(stage)||!r.waitForLift())return;
 telemetry::printf("SKILLS18 CLEARANCE APPROACH\n");
 if(!r.moveToPoint(goal.x,goal.y,2000,{.forwards=true,.maxSpeed=approach_speed}))return;
 if(!r.verifyPose(goal)||!r.waitForLift())return;
 telemetry::printf("SKILLS18 CLEARANCE VERIFIED\n");
 if(!r.liftTo(score,4000)||!r.waitForLift()||!r.verifyPose(goal))return;
 if(!r.openClaw(goal,score)||!r.delay(150))return;
 telemetry::printf("SKILLS18 RELEASE COMPLETE; verify physical points\n");
}
}
