#include "telemetry_queue.hpp"
#include "auton_commands.hpp"
#include <cmath>
#include <cstdio>

namespace robot::auton {
namespace {
bool finite(Pose p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.heading);}
bool xy(Pose a,Pose b){return a.x==b.x&&a.y==b.y;}
bool same(Pose a,Pose b){return xy(a,b)&&a.heading==b.heading;}
bool timeout(unsigned t){return t>0&&t<=15000;}
bool speed(double s){return std::isfinite(s)&&s>=1&&s<=127;}
// Pass author-selected valid LemLib parameters through; no prescribed magic pair.
bool motion_params(double max,double min,double early){
    return speed(max)&&std::isfinite(min)&&min>=0&&min<=max&&std::isfinite(early)&&early>=0;
}
bool position(Pose a,Pose b,float tolerance){return std::hypot(a.x-b.x,a.y-b.y)<=tolerance;}
float angle(Pose a,Pose b){return std::abs(std::remainder(a.heading-b.heading,360.f));}
}
Result validate(const Command* list,std::size_t count){
    if(!list||count<3||count>128)return {"command count",0};
    if(list[0].kind!=Kind::start||list[1].kind!=Kind::close||(list[count-1].kind!=Kind::stop&&list[count-1].kind!=Kind::calibrationStop))
        return {"require start, close and final stop",0};
    Pose expected{},final{};
    const bool calibration=list[count-1].kind==Kind::calibrationStop;
    Kind pending=Kind::stop;
    bool backed=false,closed=false,staged=false,waited=false,clear=false,approach=false,scored=false,held=false,released=false,checked=false;
    double lift=0;
    for(std::size_t i=0;i<count;++i){
        const auto& c=list[i];
        const auto bad=[&](const char* why){return Result{why,i};};
        if(!finite(c.target)||!std::isfinite(c.degrees))return bad("nonfinite command");
        if(c.stage_id < -1 || c.stage_id>255)return bad("invalid diagnostic stage");
        // Only one bounded, checked reverse retreat is permitted after release.
        if(released){
            if(c.kind==Kind::point){
                if(backed||pending!=Kind::stop||i+3!=count||list[i+1].kind!=Kind::position||
                   c.point.forwards||!timeout(c.timeout)||c.timeout>2000||!speed(c.point.maxSpeed)||
                   c.point.maxSpeed>30||c.point.minSpeed!=0||c.point.earlyExitRange!=0)
                    return bad("invalid post-release backoff");
                const float dx=c.target.x-final.x,dy=c.target.y-final.y;
                const float distance=std::hypot(dx,dy);
                constexpr float rad=3.14159265358979323846f/180.f;
                const float rear_heading=std::atan2(-dx,-dy)/rad;
                if(distance<2||distance>6||angle({0,0,rear_heading},final)>15||angle(c.target,final)>10)
                    return bad("backoff geometry");
                expected=c.target;pending=Kind::point;backed=true;continue;
            }
            if(c.kind==Kind::position&&backed&&pending==Kind::point&&same(c.target,expected)){
                pending=Kind::stop;continue;
            }
            if((c.kind!=Kind::stop&&!(calibration&&c.kind==Kind::calibrationStop))||pending!=Kind::stop)return bad("release must end with stop or checked backoff");
        }
        if(checked&&c.kind!=Kind::open)return bad("release check must immediately precede open");
        // Ordinary transit checks are optional in the unloaded practice path.
        // A final scoring anchor and explicit lift sequence remain required.
        if(calibration&&(c.kind==Kind::point||c.kind==Kind::heading||c.kind==Kind::pose)&&
           (pending==Kind::point||pending==Kind::heading))pending=Kind::stop;
        if(pending==Kind::point&&c.kind!=Kind::position&&c.kind!=Kind::finalPosition)return bad("missing point arrival check");
        if(pending==Kind::pose&&c.kind!=Kind::finalPosition)return bad("missing pose arrival check");
        if(pending==Kind::heading&&c.kind!=Kind::angle&&c.kind!=Kind::staging&&c.kind!=Kind::approach)return bad("missing heading arrival check");
        switch(c.kind){
        case Kind::start:
            if(i!=0)return bad("pose reset only at start");
            expected=c.target;
            break;
        case Kind::close:
            if(i!=1)return bad("close only at start");
            closed=true;
            break;
        case Kind::point:
            if(!closed||scored||!timeout(c.timeout)||!speed(c.point.maxSpeed)||
               !std::isfinite(c.point.minSpeed)||!std::isfinite(c.point.earlyExitRange))return bad("invalid point motion");
            if(!motion_params(c.point.maxSpeed,c.point.minSpeed,c.point.earlyExitRange))return bad("invalid point parameters");
            if(!calibration&&(c.point.minSpeed!=0||c.point.earlyExitRange!=0))return bad("legacy route requires precision exit");
            if(lift>0&&(!clear||!approach))return bad("missing lift clearance/approach check");
            expected.x=c.target.x;expected.y=c.target.y;pending=Kind::point;staged=false;approach=false;
            break;
        case Kind::pose:
            // Narrow extension: only the final raised-lift approach in unloaded calibration.
            if(list[count-1].kind!=Kind::calibrationStop||!closed||scored||lift<=0||
               !clear||!approach||!waited||!timeout(c.timeout)||c.timeout>3500||
               !c.pose.forwards||!speed(c.pose.maxSpeed)||c.pose.maxSpeed>40||
               !std::isfinite(c.pose.lead)||c.pose.lead<0||c.pose.lead>1||
               !std::isfinite(c.pose.horizontalDrift)||c.pose.horizontalDrift<0||c.pose.horizontalDrift>15||
               !motion_params(c.pose.maxSpeed,c.pose.minSpeed,c.pose.earlyExitRange))
                return bad("invalid raised-lift calibration pose motion");
            expected=c.target;pending=Kind::pose;staged=false;approach=false;
            break;
        case Kind::heading:
            if(!closed||scored||!timeout(c.timeout)||!speed(c.turn.maxSpeed)||
               !std::isfinite(c.turn.earlyExitRange))return bad("invalid heading motion");
            if(!motion_params(c.turn.maxSpeed,c.turn.minSpeed,c.turn.earlyExitRange))return bad("invalid turn parameters");
            if(!calibration&&(c.turn.minSpeed!=0||c.turn.earlyExitRange!=0))return bad("legacy route requires precision exit");
            if(lift>0&&!clear)return bad("missing lift clearance check");
            expected.heading=c.target.heading;pending=Kind::heading;staged=false;approach=false;
            break;
        case Kind::position:
            if(pending!=Kind::point||!xy(c.target,expected))return bad("position check must match point target");
            pending=Kind::stop;
            break;
        case Kind::angle:
            if(pending!=Kind::heading||c.target.heading!=expected.heading)return bad("heading check must match turn target");
            pending=Kind::stop;
            break;
        case Kind::staging:
            if(lift!=0||!same(c.target,expected))return bad("invalid lift staging anchor");
            pending=Kind::stop;staged=true;
            break;
        case Kind::raise:
            if(!closed||!staged||lift!=0||scored||c.degrees<=0||c.degrees>396||!timeout(c.timeout))return bad("unsafe lift raise");
            lift=c.degrees;waited=false;clear=false;
            break;
        case Kind::waitLift: waited=true;
            break;
        case Kind::clearance:
            if(!waited||lift<=0||c.degrees!=lift)return bad("clearance requires settled raised target");
            clear=true;
            break;
        case Kind::approach:
            if(!clear||!waited||!same(c.target,expected))return bad("invalid approach anchor or clearance");
            pending=Kind::stop;approach=true;
            break;
        case Kind::finalPosition:
            if((pending!=Kind::point&&pending!=Kind::pose)||!clear||!same(c.target,expected))return bad("invalid final anchor");
            pending=Kind::stop;scored=true;final=c.target;
            break;
        case Kind::lower:
            if(!scored||lift<=0||c.degrees!=0||!timeout(c.timeout))return bad("lower requires final position, target zero");
            lift=0;clear=false;waited=false;held=false;
            break;
        case Kind::releaseHold:
            if(!scored||lift!=0||!waited||c.timeout<200||!timeout(c.timeout))return bad("release requires settled home and >=200ms hold");
            held=true;
            break;
        case Kind::releaseCheck:
            if(!scored||!held||!waited||lift!=0||(!calibration&&!same(c.target,final)))return bad("missing release conditions");
            // Calibration can use a measured endpoint distinct from the commanded pose.
            // Only the exact hold/check/open/stop suffix is accepted; no retreat.
            if(calibration&&(i==0||list[i-1].kind!=Kind::releaseHold||i+3!=count||list[i+1].kind!=Kind::open))
                return bad("calibration release must be final and follow hold");
            checked=true;
            break;
        case Kind::open:
            if(!checked||!closed)return bad("premature claw release");
            closed=false;released=true;checked=false;
            break;
        case Kind::calibrationStop:
            if(i!=count-1||i==0||!scored||lift!=0||!waited||!held||pending!=Kind::stop||
               !((closed&&!released&&list[i-1].kind==Kind::releaseHold)||(!closed&&released&&list[i-1].kind==Kind::open)))
                return bad("calibration requires stopped scoring approach, settled home and optional verified release");
            break;
        case Kind::stop:
            if(i!=count-1||lift!=0)return bad("stop must be final with lift home target");
            // A drive-only diagnostic may stop without scoring. Once a scoring
            // approach has been accepted, commanding home alone is not completion.
            if(scored&&!released)return bad("scoring sequence requires verified claw release before stop");
            break;
        case Kind::swing: case Kind::toggle:
            return bad("unsupported command: pose/swing/toggle deferred");
        default:return bad("unknown command");
        }
    }
    return {};
}

Result execute(const Command* list,std::size_t count,Port& port){
    auto result=validate(list,count);
    if(!result)return result; // No hardware acquisition or cleanup calls on invalid input.
    if(!port.begin()){port.finish("startup rejected");return {"startup rejected",0};}
    struct Cleanup {Port& port;Result& result;~Cleanup(){port.finish(result.error);}} cleanup{port,result};
    const unsigned started=port.now();
    Sample sample{}; double clearance=0;
    Pose final{},release_anchor{};
    bool retreat=false, opened=false, release_skipped=false;
    const bool has_backoff=count>=4&&list[count-4].kind==Kind::open&&list[count-3].kind==Kind::point;
    // Calibration pose errors are diagnostic. Optional release uses the explicit
    // measured anchor; a miss skips release without latching a movement fault.
    const bool calibration=list[count-1].kind==Kind::calibrationStop;
    const auto pose_check=[&](bool ok,const char* name,Pose target){
        if(ok)return;
        if(calibration)telemetry::printf("CALIBRATION POSE WARNING check=%s xy_error=%.3f heading_error=%.2f; continuing unloaded practice\n",name,std::hypot(sample.pose.x-target.x,sample.pose.y-target.y),angle(sample.pose,target));
        else result.error=name;
    };
    const auto tick=[&](){
        if(port.now()-started>=15000u){result.error="overall autonomous deadline";return false;}
        if(!port.service(sample)){result.error="owner/mode/A/sensor/lift failure";return false;}
        if(!finite(sample.pose)||!std::isfinite(sample.lift)||!sample.lift_ok){result.error="invalid feedback/lift timeout";return false;}
        if(clearance>0&&sample.lift<clearance-8.0){result.error="clearance lost";return false;}
        if(opened&&has_backoff&&(!sample.settled||std::abs(sample.lift)>4)){
            result.error="backoff lift home lost";return false;
        }
        return true;
    };
    for(std::size_t i=0;i<count;++i){
        result.command=i;const auto& c=list[i];
        if(!tick())return result;
        if(c.stage_id>=0)port.stage(c.stage_id);
        switch(c.kind){
        case Kind::start:if(!port.setPose(c.target))result.error="pose reset rejected";
            break;
        case Kind::close:if(!port.claw(false))result.error="close rejected";
            break;
        case Kind::point:case Kind::heading:case Kind::pose:{
            if(c.kind==Kind::pose&&(!sample.settled||sample.moving||clearance<=0||std::abs(sample.lift-clearance)>4)){
                result.error="pose approach requires settled raised lift and stopped drive";break;
            }
            if(opened){
                if(!has_backoff||sample.moving||!position(sample.pose,final,1)){
                    result.error="backoff start pose";break;
                }
                retreat=true;
            }
            const unsigned start=port.now();
            if(!port.motion(c)){result.error="motion rejected";
            break;}
            // Same 100ms dispatch grace and timeout+150ms native watchdog as V8.
            do {
                port.delay10();if(!tick())return result;
                if(port.now()-start>c.timeout+150u&&sample.moving){result.error="native drive watchdog";return result;}
            }while(port.now()-start<100u||sample.moving);
            port.driveExit(c.stage_id,port.now()-start);
            // Native completion is a report, not a second drivetrain stop command.
            if(calibration){
                const float xy_error=std::hypot(sample.pose.x-c.target.x,sample.pose.y-c.target.y);
                const float heading_error=angle(sample.pose,c.target);
                if(c.kind==Kind::heading)telemetry::printf("NATIVE MOTION RESULT stage=%d heading_error=%.2f (diagnostic only)\n",c.stage_id,heading_error);
                else if(c.kind==Kind::pose)telemetry::printf("NATIVE MOTION RESULT stage=%d xy_error=%.3f heading_error=%.2f (diagnostic only)\n",c.stage_id,xy_error,heading_error);
                else telemetry::printf("NATIVE MOTION RESULT stage=%d xy_error=%.3f (diagnostic only)\n",c.stage_id,xy_error);
            }
            break;
        }
        case Kind::position:
            if(retreat){
                if(sample.moving||!position(sample.pose,c.target,1)||angle(sample.pose,c.target)>10)
                    result.error="backoff arrival";
            }else pose_check(position(sample.pose,c.target,2),"transit position",c.target);
            break;
        case Kind::angle:pose_check(angle(sample.pose,c.target)<=8,"transit heading",{sample.pose.x,sample.pose.y,c.target.heading});
            break;
        case Kind::staging:
            pose_check(position(sample.pose,c.target,2)&&angle(sample.pose,c.target)<=8,"raise pose",c.target);
            break;
        case Kind::raise:case Kind::lower:
            if(c.kind==Kind::lower)clearance=0;
            if(!port.lift(c.degrees,c.timeout))result.error="lift target rejected";
            break;
        case Kind::waitLift:
            while(!sample.settled){port.delay10();if(!tick())return result;}break;
        case Kind::clearance:
            if(!sample.settled||std::abs(sample.lift-c.degrees)>4)result.error="lift clearance";
            else clearance=c.degrees;
            break;
        case Kind::approach:
            if(!sample.settled||std::abs(sample.lift-clearance)>4)result.error="approach alignment or clearance";
            else if(calibration)pose_check(position(sample.pose,c.target,2)&&angle(sample.pose,c.target)<=8,"approach alignment",c.target);
            else if(!position(sample.pose,c.target,2)||angle(sample.pose,c.target)>8)result.error="approach alignment or clearance";
            break;
        case Kind::finalPosition:
            pose_check(position(sample.pose,c.target,1),"final position",c.target);
            if(!result.error&&angle(sample.pose,c.target)>4)port.headingWarning(angle(sample.pose,c.target));
            if(calibration)telemetry::printf("CALIBRATION FINAL HEADING target=%.2f actual=%.2f error=%.2f (before lowering)\n",c.target.heading,sample.pose.heading,angle(sample.pose,c.target));
            final=c.target;
            break;
        case Kind::releaseHold:{
            const unsigned start=port.now();
            while(port.now()-start<c.timeout){port.delay10();if(!tick())return result;}
            if(!sample.settled)result.error="lower hold drift";
            break;
        }
        case Kind::releaseCheck:case Kind::open:{
            if(c.kind==Kind::releaseCheck){
                release_anchor=calibration?c.target:final;
                if(calibration)telemetry::printf("CALIBRATION RELEASE CHECK xy_error=%.3f heading_error=%.2f lift=%.2f settled=%d moving=%d\n",std::hypot(sample.pose.x-release_anchor.x,sample.pose.y-release_anchor.y),angle(sample.pose,release_anchor),sample.lift,(int)sample.settled,(int)sample.moving);
            }
            if(!sample.settled||std::abs(sample.lift)>4||sample.moving)result.error="final position or lift drift";
            else if(calibration&&(release_skipped||!position(sample.pose,release_anchor,1))){
                if(!release_skipped)telemetry::printf("CALIBRATION RELEASE SKIPPED xy_error=%.3f from measured scoring anchor; claw stays closed; driver handoff allowed\n",std::hypot(sample.pose.x-release_anchor.x,sample.pose.y-release_anchor.y));
                release_skipped=true;
            }
            else if(!position(sample.pose,release_anchor,1))result.error="final position or lift drift";
            else if(c.kind==Kind::open){
                if(!port.claw(true,release_anchor))result.error="claw open rejected";
                else if(has_backoff){
                    opened=true;
                    const unsigned release_time=port.now();
                    // Allow the pneumatic claw time to open before reversing.
                    while(port.now()-release_time<200u){
                        port.delay10();if(!tick())return result;
                        if(sample.moving||!position(sample.pose,final,1)){
                            result.error="post-release pose drift";return result;
                        }
                    }
                }
            }
            break;}
        case Kind::calibrationStop:
            if(sample.moving||!sample.settled||std::abs(sample.lift)>4)
                result.error="calibration stop not settled";
            else pose_check(position(sample.pose,final,1),"calibration final position",final);
            break;
        case Kind::stop:break; // Cleanup revokes and drains exactly once.
        default:result.error="unsupported command";
            break;
        }
        if(!result)return result;
    }
    return result;
}
}
