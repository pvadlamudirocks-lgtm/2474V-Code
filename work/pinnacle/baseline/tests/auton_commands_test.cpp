#include "auton_commands.hpp"
#include "v8_lift_service.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
using namespace robot::auton;
std::vector<Command> authored;
namespace robot::auton { void runAutonomous(std::initializer_list<Command> c){authored.assign(c);} }
// Generated directly from the current src/autons.cpp by the test runner.
#include "authored_pinnacle.hpp"

struct Fake final:Port {
    unsigned time=0,finish_at=0,target_at=0,target_timeout=4000,release_at=0,home_settled_at=0;
    int begins=0,finishes=0,drains=0,services=0,opens=0,motion_count=0,warnings=0,stage_id=-1;
    bool owned=false,moving=false,stuck=false,wrong_pose=false,stall_lift=false,lose_clearance=false;
    bool fail_begin=false,fail_write=false,release_drift=false,heading_drift=false,emergency=false,disabled=false;
    unsigned abort_at=~0u; int left=0,right=0,lift_mv=0;
    Pose pose{}; double target=0,p=0;
    V8LiftService pi;
    std::vector<Command> motions;
    std::vector<int> stages;
    std::string failure;
    bool begin()override{++begins;owned=!fail_begin;return owned&&pi.begin(0,time);}
    unsigned now()override{return time;}
    void delay10()override{time+=10;}
    bool service(Sample& s)override{
        assert(owned);++services;
        if(time>=abort_at||emergency||disabled||fail_write)return false;
        if(moving&&!stuck&&time>=finish_at){moving=false;left=right=0;}
        if(!stall_lift)p=target;
        if(lose_clearance&&motion_count>=5)p=target-9;
        if(release_drift&&stage_id==3)p=10;
        if(!pi.update(p,time,lift_mv))return false;
        auto st=pi.status();
        if(target==0&&st.settled&&motion_count==6&&!home_settled_at)home_settled_at=time;
        s={pose,p,st.settled,st.result==robot::mechanisms::LiftResult::running||st.result==robot::mechanisms::LiftResult::reached,moving};
        return true;
    }
    bool setPose(Pose q)override{pose=q;return true;}
    bool claw(bool open,Pose={})override{if(open){++opens;release_at=time;}return true;}
    bool motion(const Command& c)override{
        assert(owned);motions.push_back(c);++motion_count;moving=true;finish_at=time+120;left=right=65;
        if(c.kind==Kind::point){pose.x=c.target.x;pose.y=c.target.y;}
        else pose.heading=c.target.heading;
        if(wrong_pose)pose.x+=3;
        if(heading_drift&&motion_count==6)pose.heading+=20;
        return true;
    }
    bool lift(double d,unsigned timeout)override{target=d;target_at=time;target_timeout=timeout;return pi.target(d,timeout,p,time);}
    void stage(int id)override{stage_id=id;stages.push_back(id);}
    void headingWarning(float)override{++warnings;}
    void finish(const char* why)override{++finishes;++drains;owned=false;moving=false;left=right=lift_mv=0;failure=why?why:"";}
};
Result run(std::vector<Command> c,Fake& f){return execute(c.data(),c.size(),f);}
void reject(std::vector<Command> c){Fake f;assert(!run(c,f));assert(f.begins==0&&f.services==0&&f.finishes==0);}
std::size_t index(Kind k){for(std::size_t i=0;i<authored.size();++i)if(authored[i].kind==k)return i;assert(false);return 0;}
void stopped(Fake& f){assert(f.finishes==1&&f.drains==1&&!f.owned&&!f.moving&&!f.left&&!f.right&&!f.lift_mv&&!f.opens);}
int main(){
    pinnacle_commands();assert(authored.size()==23);assert(validate(authored.data(),authored.size()));
    const std::vector<Kind> kinds={Kind::start,Kind::close,Kind::point,Kind::position,Kind::heading,Kind::angle,
        Kind::point,Kind::position,Kind::heading,Kind::staging,Kind::raise,Kind::waitLift,Kind::clearance,
        Kind::heading,Kind::approach,Kind::point,Kind::finalPosition,Kind::lower,Kind::waitLift,
        Kind::releaseHold,Kind::releaseCheck,Kind::open,Kind::stop};
    for(std::size_t i=0;i<kinds.size();++i)assert(authored[i].kind==kinds[i]);
    Fake normal;assert(run(authored,normal));assert(normal.opens==1&&normal.finishes==1&&normal.drains==1);
    assert(normal.release_at-normal.home_settled_at>=200);
    assert(normal.motions.size()==6);
    const float xs[]={.021f,0,-18.874f,0,0,-26.130f},ys[]={20.308f,0,17.003f,0,0,15.432f};
    const float hs[]={0,298.38f,0,213.55f,253.21f,0};
    const unsigned ts[]={3500,2200,3500,2200,1800,2500};
    const int speeds[]={65,55,65,55,55,40},ids[]={4,5,8,10,12,9};
    for(int i=0;i<6;++i){const auto& c=normal.motions[i];assert(c.timeout==ts[i]&&c.stage_id==ids[i]);
        if(c.kind==Kind::point){assert(c.target.x==xs[i]&&c.target.y==ys[i]&&c.point.forwards&&c.point.maxSpeed==speeds[i]&&c.point.minSpeed==0&&c.point.earlyExitRange==0);}
        else assert(c.target.heading==hs[i]&&c.turn.maxSpeed==speeds[i]&&c.turn.minSpeed==0&&c.turn.earlyExitRange==0);
    }
    assert(authored[index(Kind::raise)].degrees==361.67&&authored[index(Kind::raise)].timeout==4000);
    assert(authored[index(Kind::lower)].degrees==0&&authored[index(Kind::lower)].timeout==4000);
    // Valid edits change execution order, without any runtime route switch.
    auto edited=authored;
    edited.insert(edited.begin()+2,{moveToPoint(1,2,1000,{.maxSpeed=30}),checkPosition({1,2,0})});
    Fake inserted;assert(run(edited,inserted)&&inserted.motions.size()==7&&inserted.motions[0].target.x==1);
    edited.erase(edited.begin()+2,edited.begin()+4);Fake removed;assert(run(edited,removed)&&removed.motions.size()==6);
    auto freeMoves=std::vector<Command>{setStartPose(0,0,0),closeClaw(),moveToPoint(1,2,1000),checkPosition({1,2}),
        moveToPoint(3,4,1000),checkPosition({3,4}),stopAndRelease()};
    Fake first;assert(run(freeMoves,first));std::swap(freeMoves[2],freeMoves[4]);std::swap(freeMoves[3],freeMoves[5]);
    Fake reordered;assert(run(freeMoves,reordered));assert(reordered.motions[0].target.x==3);
    // Missing gates and premature release must fail with zero hardware calls.
    for(Kind k:{Kind::staging,Kind::clearance,Kind::approach,Kind::finalPosition,Kind::releaseHold,Kind::releaseCheck}){
        auto c=authored;c.erase(c.begin()+index(k));reject(c);
    }
    // A home command is not proof that the mechanism has reached home.
    // Incomplete scoring sequences must not be reported as successful routines.
    for(Kind k:{Kind::lower,Kind::releaseHold,Kind::releaseCheck}){
        auto c=authored;c.resize(index(k)+1);c.push_back(stopAndRelease());reject(c);
    }
    {auto c=authored;c.insert(c.begin()+2,openClaw());reject(c);}
    {auto c=authored;c[index(Kind::point)].point.maxSpeed=128;reject(c);}
    {auto c=authored;c[index(Kind::point)].point.maxSpeed=std::numeric_limits<float>::quiet_NaN();reject(c);}
    {auto c=authored;c[index(Kind::point)].timeout=0;reject(c);}
    {auto c=authored;c[index(Kind::point)].point.minSpeed=15;reject(c);}
    {auto c=authored;c[index(Kind::point)].point.earlyExitRange=1;reject(c);}
    {auto c=authored;c[index(Kind::raise)].degrees=397;reject(c);}
    {auto c=authored;c[index(Kind::releaseHold)].timeout=199;reject(c);}
    {auto c=authored;c[index(Kind::releaseCheck)].target.x+=1;reject(c);}
    for(auto command:{moveToPose({1,2,3},1000,{.horizontalDrift=8,.lead=.6f}),swingToHeading(90,1000),toggleFor(395)}){
        auto c=authored;c.insert(c.begin()+2,command);reject(c);
    }
    Fake stalled;stalled.stall_lift=true;assert(!run(authored,stalled));stopped(stalled);
    Fake lost;lost.lose_clearance=true;auto loss=run(authored,lost);assert(!loss&&std::string(loss.error)=="clearance lost");stopped(lost);
    Fake drive;drive.stuck=true;auto timeoutResult=run(authored,drive);assert(!timeoutResult&&std::string(timeoutResult.error)=="native drive watchdog");stopped(drive);
    Fake arrival;arrival.wrong_pose=true;assert(!run(authored,arrival));stopped(arrival);
    Fake abort;abort.abort_at=150;assert(!run(authored,abort));stopped(abort);
    Fake emergency;emergency.emergency=true;assert(!run(authored,emergency));stopped(emergency);
    Fake disabled;disabled.disabled=true;assert(!run(authored,disabled));stopped(disabled);
    Fake write;write.fail_write=true;assert(!run(authored,write));stopped(write);
    Fake drift;drift.release_drift=true;assert(!run(authored,drift));stopped(drift);
    Fake warning;warning.heading_drift=true;assert(run(authored,warning)&&warning.warnings==1&&warning.opens==1);
    {auto c=authored;c[index(Kind::releaseHold)].timeout=15000;Fake deadline;auto r=run(c,deadline);assert(!r&&std::string(r.error)=="overall autonomous deadline");stopped(deadline);}
    // Wrap-safe clocks, startup refusal, immutable default/rollback tested by runner.
    Fake wrap;wrap.time=0xfffffff0u;assert(run(authored,wrap));
    Fake begin;begin.fail_begin=true;assert(!run(authored,begin)&&begin.motions.empty());
    // Exact reduced-voltage PI behavior, tolerance/settling, protected descent.
    V8LiftService pi;int mv=0;assert(pi.begin(0,0));assert(pi.target(361.67,4000,0,0));
    assert(pi.update(0,10,mv)&&mv==6000); // anti-windup at saturation
    assert(pi.update(350,20,mv)&&mv==991); // trunc(80*11.67)=933, plus integral 58.35
    for(unsigned t=30;t<=230;t+=10)assert(pi.update(361.67,t,mv));
    assert(pi.status().settled&&pi.status().result==robot::mechanisms::LiftResult::reached);
    assert(pi.target(0,4000,361.67,230));assert(pi.update(30,240,mv)&&mv==-1500);
    assert(pi.update(2,250,mv)&&mv==0);
    assert(!pi.update(401,260,mv));
    V8LiftService limit;assert(limit.begin(0,0));assert(limit.target(361.67,40,0,0));assert(!limit.update(0,40,mv));
    V8LiftService gap;assert(gap.begin(0,0));assert(!gap.update(0,101,mv));
    std::cout<<"PASS command sequence, edits, validation, faults, cleanup, deadlines, V8 PI\n";
}
