#pragma once
#include "auton_commands.hpp"
#include "competition_session.hpp"

// One small authoring interface; uses the existing LemLib chassis and V8 lift
// service. A failed operation makes subsequent operations no-ops. No direct
// motor writes or new control task. Coordinates are inches, headings degrees.
namespace robot::auton {
class Routine {
    struct State;
    State& s_;
    explicit Routine(State& s):s_(s){}
    friend void runPractice(const char*,Pose,unsigned,void(*)(Routine&),bool);
    bool move(Command);
public:
    Routine(const Routine&)=delete;
    Routine& operator=(const Routine&)=delete;
    bool moveToPoint(float x,float y,unsigned timeout,MoveToPointParams p={});
    bool turnToHeading(float h,unsigned timeout,TurnToHeadingParams p={});
    bool moveToPose(float x,float y,float h,unsigned timeout,MoveToPoseParams p={});
    bool liftTo(double degrees,unsigned timeout=4000); // starts asynchronously
    bool waitForLift(); // continues servicing lift and watchdog
    bool verifyRetreatTransit(Pose measured); // bounded non-contact retreat only
    bool prepareStackPickup(Pose staging,Pose pickup); // bounded transit recovery and slow final approach
    bool verifyPose(Pose measured); // odometry check, physical qualification still required
    bool verifyTransit(Pose measured,bool recover_curved=false); // non-contact staging only, stopped; no corrective movement
    // Unloaded clear-space practice only: single continuous final line, no retry.
    bool finalApproach(Pose measured,unsigned timeout=1400);
    bool finalApproach(Pose measured,unsigned timeout,float maxForward);
    bool rollingApproach(Pose start,Pose stage,Pose measured,unsigned timeout);
    bool fastPreload(Pose start,Pose wall,Pose stage,Pose score,double clearance,unsigned timeout=3500);
    bool verifyApproach(Pose measured);
    bool closeClaw(); // stopped drive, settled lift
    bool openClaw(Pose measured_target,double lift_degrees); // stopped, settled, checked pose
    bool toggleFor(unsigned ms); // existing bounded pulse, stopped drive/lift
    bool delay(unsigned ms); // services lift; never use a raw delay in a route
    bool ok() const;
};
// Supervised non-field competition-switch practice only. Physically align
// at the declared start, start with lift home, and verify clear swept path.
void runPractice(const char* name,Pose start,unsigned deadline,void(*body)(Routine&));
void runPractice(const char* name,Pose start,unsigned deadline,void(*body)(Routine&),bool fast_lift_trial);
// Explicit real-mode session. Default match is preload-only; development is
// non-field only. Built-in Timed Run is accepted; normal Run never starts auton.
void runCompetitionSession(competition::Profile profile,Pose start,void(*body)(Routine&));
}
namespace competition_autons {
// Return false to use the existing fixed-case or legacy route selection.
bool run();
}
