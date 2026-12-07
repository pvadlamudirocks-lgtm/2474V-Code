#pragma once
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include "robot_geometry.hpp"

// Hardware-free authoring, validation and execution. No tasks or motor writers.
namespace robot::auton {
struct Pose { float x=0, y=0, heading=0; };
struct MoveToPointParams { bool forwards=true; float maxSpeed=127, minSpeed=0, earlyExitRange=0; };
struct TurnToHeadingParams { int maxSpeed=127, minSpeed=0; float earlyExitRange=0; };
struct MoveToPoseParams { bool forwards=true; float horizontalDrift=0, lead=.6f, maxSpeed=127, minSpeed=0, earlyExitRange=0; };
enum class Kind { start, close, point, heading, position, angle, staging, raise, waitLift,
    clearance, approach, finalPosition, lower, releaseHold, releaseCheck, open, stop,
    pose, swing, toggle, calibrationStop };
struct Command {
    Kind kind; Pose target{}; unsigned timeout=0; double degrees=0;
    MoveToPointParams point{}; TurnToHeadingParams turn{}; MoveToPoseParams pose{};
    int stage_id=-1;
    constexpr Command stage(int id) const { auto copy=*this; copy.stage_id=id; return copy; }
};
constexpr Command setStartPose(float x,float y,float h){return {Kind::start,{x,y,h}};}
constexpr Command closeClaw(){return {Kind::close};}
constexpr Command moveToPoint(Pose p,unsigned timeout,MoveToPointParams params={}){Command c{Kind::point,p,timeout};c.point=params;return c;}
constexpr Command moveToPoint(float x,float y,unsigned timeout,MoveToPointParams params={}){return moveToPoint({x,y,0},timeout,params);}
constexpr Command turnToHeading(float h,unsigned timeout,TurnToHeadingParams params={}){Command c{Kind::heading,{0,0,h},timeout};c.turn=params;return c;}
constexpr Command checkPosition(Pose p){return {Kind::position,p};}
constexpr Command checkHeading(float h){return {Kind::angle,{0,0,h}};}
constexpr Command requireLiftStaging(Pose p){return {Kind::staging,p};}
constexpr Command raiseLift(double deg,unsigned timeout=4000){Command c{Kind::raise};c.degrees=deg;c.timeout=timeout;return c;}
constexpr Command waitForLift(){return {Kind::waitLift};}
constexpr Command requireLiftClearance(double deg){Command c{Kind::clearance};c.degrees=deg;return c;}
constexpr Command requireApproach(Pose p){return {Kind::approach,p};}
constexpr Command checkFinalPosition(Pose p){return {Kind::finalPosition,p};}
constexpr Command lowerLift(double deg=0,unsigned timeout=4000){Command c{Kind::lower};c.degrees=deg;c.timeout=timeout;return c;}
inline Command raiseLiftHeight(double inches,geometry::HeightReference ref,unsigned timeout=4000){
 const auto d=geometry::liftDegrees(inches,ref);
 return raiseLift(d&&*d<=geometry::height_command_ceiling_deg?*d:std::numeric_limits<double>::quiet_NaN(),timeout);
}
inline Command lowerLiftHeight(double inches,geometry::HeightReference ref,unsigned timeout=4000){
 const auto d=geometry::liftDegrees(inches,ref);
 return lowerLift(d&&*d<=geometry::height_command_ceiling_deg?*d:std::numeric_limits<double>::quiet_NaN(),timeout);
}
constexpr Command holdForRelease(unsigned ms=200){Command c{Kind::releaseHold};c.timeout=ms;return c;}
constexpr Command verifyRelease(Pose p){return {Kind::releaseCheck,p};}
constexpr Command openClaw(){return {Kind::open};}
constexpr Command stopAndRelease(){return {Kind::stop};}
constexpr Command stopForCalibration(){return {Kind::calibrationStop};}
// Reserved typed extensions: preflight rejects these before Port::begin().
constexpr Command moveToPose(Pose p,unsigned timeout,MoveToPoseParams params={}){Command c{Kind::pose,p,timeout};c.pose=params;return c;}
constexpr Command swingToHeading(float h,unsigned timeout){return {Kind::swing,{0,0,h},timeout};}
constexpr Command toggleFor(unsigned ms){return {Kind::toggle,{},ms};}
struct Result { const char* error=nullptr; std::size_t command=0; explicit operator bool() const {return error==nullptr;} };
Result validate(const Command* commands,std::size_t count);
struct Sample { Pose pose; double lift=0; bool settled=false, lift_ok=false, moving=false; };
class Port {
public:
    virtual ~Port()=default;
    virtual bool begin()=0;
    virtual unsigned now()=0;
    virtual bool service(Sample& sample)=0; // sole lift PI service, <=10 ms
    virtual void delay10()=0;
    virtual bool setPose(Pose)=0;
    virtual bool claw(bool open,Pose release={})=0;
    virtual bool motion(const Command&)=0;
    virtual bool lift(double target,unsigned timeout)=0;
    virtual void stage(int) {}
    virtual void driveExit(int,unsigned) {}
    virtual void headingWarning(float) {}
    virtual void finish(const char* failure)=0; // revoke, zero, cancel AND drain
};
Result execute(const Command*,std::size_t,Port&);
// Production entry point; execution remains synchronous in competition_service.
void runAutonomous(std::initializer_list<Command> commands);
// Unloaded, field-disconnected diagnostic; no scoring or toggle actions.
void runLiftDriveOverlapDiagnostic();
}
