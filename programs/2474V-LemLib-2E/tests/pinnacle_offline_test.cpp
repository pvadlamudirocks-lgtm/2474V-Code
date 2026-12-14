#include "pinnacle_offline.hpp"
#include "pinnacle_config.hpp"
#include "pinnacle_authoring.hpp"
#include "override_authoring.hpp"
#include "native_stationarity.hpp"
#include <cassert>
#include <cstdio>
#include <vector>
#include <string>
using namespace robot::pinnacle;
int checks=0;
#define CHECK(x) do{++checks;if(!(x)){std::printf("FAIL line %d: %s\n",__LINE__,#x);std::fflush(stdout);std::abort();}}while(0)
bool near(double a,double b){return std::abs(a-b)<.001;}
struct Fake:Port{
 unsigned t=0,started=0,last_claw_at=0,min_claw_gap=100000;unsigned loader_calls=0,reports=0,failed_reports=0,motion_ms=300;int closes=0;int begin_count=0,finish_count=0,opens=0,moves=0,lifts=0,stop_count=0;
 bool fail_service=false,clear=true,bad_stop=false,bad_heading=false,bad_lift=false,reject_open=false;
 bool drift=false,active=false,bad_range=false,near_range=false,loss_after_raise=false,fail_begin=false;Pose pose{},from{},target{};double z=0;std::string failure;
 bool begin()override{++begin_count;return !fail_begin;}unsigned now()override{return t;}void delay10()override{t+=10;}
 bool service(robot::auton::Sample& s)override{
  if(fail_service)return false;
  if(active){double f=std::min(1.,double(t-started)/motion_ms);pose={float(from.x+(target.x-from.x)*f),float(from.y+(target.y-from.y)*f),target.heading};if(f>=1)active=false;}
  if(drift&&moves==2)pose.x=5;
  if(loss_after_raise&&moves==3&&z==10)pose.x=5;
  s={pose,bad_lift?z+10:z,true,true,active};if(bad_heading&&opens==0)s.pose.heading+=10;
  return true;
 }
 bool setPose(Pose p)override{pose=p;return true;}
 bool claw(bool open,Pose={})override{CHECK(!open);++closes;last_claw_at=t;return true;}
 bool motion(const robot::auton::Command& c)override{min_claw_gap=std::min(min_claw_gap,t-last_claw_at);from=pose;target=c.target;started=t;active=true;++moves;return true;}
 bool lift(double d,unsigned)override{min_claw_gap=std::min(min_claw_gap,t-last_claw_at);z=d;++lifts;return true;}
 void finish(const char* e)override{++finish_count;active=false;failure=e?e:"";}
 bool stationary()override{return !active&&!bad_stop;}
 bool openAt(Pose,double,double,double,double)override{if(reject_open)return false;++opens;last_claw_at=t;return true;}
 bool closeAt(Pose p,double lift,double xy,double h,double lt)override{++closes;last_claw_at=t;return stationary()&&std::hypot(pose.x-p.x,pose.y-p.y)<=xy&&std::abs(headingError(pose.heading,p.heading))<=h&&std::abs(z-lift)<=lt;}
 void stageResult(unsigned,const Stage&,unsigned,const char* error)override{++reports;if(error)++failed_reports;}
 bool loaderClear()override{++loader_calls;min_claw_gap=std::min(min_claw_gap,t-last_claw_at);return clear;}
 bool checkpoint(const Stage&,const robot::auton::Sample&)override{return true;}
 Range range(int)override{return {near_range?254:500,63,50,0,t,true,!bad_range};}
 bool geometryValid(int,double)override{return true;}
 void stopMotion()override{active=false;++stop_count;}
};
Stage action(Action a,Pose at={},double z=0){Stage s;s.action=a;s.target=at;s.lift=z;s.timeout=1000;s.claw_dwell_ms=100;return s;}
Stage move(Pose from,Pose to){auto s=action(Action::move,to);s.from=from;s.speed=20;s.corridor=.5;s.clearance=0;s.reverse=to.y<from.y;return s;}
std::vector<Stage> stages(){return {
 action(Action::close),action(Action::lift,{},10),action(Action::score_open,{},10),
 move({0,0,0},{0,-4,0}),action(Action::lift,{},0),
 action(Action::collection_open,{0,-4,0},0),action(Action::close,{0,-4,0},0),action(Action::loader_handoff),
 move({0,-4,0},{0,-8,0}),action(Action::lift,{},10),move({0,-8,0},{0,0,0}),action(Action::score_open,{},10)};}
Plan plan(std::vector<Stage>& ss){Plan p;p.qualified=p.frame_verified=true;p.start={0,0,0};p.stages=ss.data();p.count=ss.size();p.xy_tolerance=.5;p.heading_tolerance=1;p.lift_tolerance=2;
 p.goal_retreat_before_lower=p.goal_retreat_before_turn=p.extraction_before_raise=p.extraction_before_turn=3;
 p.preload=p.stack={1,10,10};p.collection_lift=p.safe_retreat_lift=0;return p;}
int main(){
 CHECK(config::uniquePorts());CHECK(!config::native_review_approved);CHECK(validate(config::plan));
 for(int h:{0,90,180,270,359}){double r=h*radians;auto v=relative({10,20,float(h)},{float(10+8*std::sin(r)),float(20+8*std::cos(r)),float(h)},2,.5);CHECK(v.valid&&v.straight&&near(v.forward,8)&&near(v.right,0));
 auto reverse=relative({0,0,float(h)},{float(-4*std::sin(r)),float(-4*std::cos(r)),float(h)},2,.5);CHECK(near(reverse.forward,-4));}
 CHECK(near(relative({0,0,359},{0,0,1},3,.5).heading,2));
 CHECK(!relative({0,0,0},{1,3,0},2,.5).straight);CHECK(!relative({NAN,0,0},{},2,.5).valid);
 Capture c;c.reset(4);CHECK(c.accept(4,0,true));CHECK(!c.accept(4,1,true));CHECK(!c.accept(3,2000,true));CHECK(c.accept(4,1100,true));c.retry();CHECK(c.event==0&&c.trial==2);c.reset(5);CHECK(!c.accept(4,5000,true));CHECK(c.accept(5,5000,true));
 CHECK(movingEvent(Mode::raise_loaded));CHECK(!movingEvent(Mode::gap_stack));CHECK(eventCount(Mode::lift_positions)==6);
 std::array<Range,3> rs{{{254,63,20,0,100,true,true},{254,63,20,0,110,true,true},{254,63,20,0,120,true,true}}};
 SensorGeometry g{true,false,2,3,0,0,1};Wall w;w.configured=w.unobstructed=true;w.min_mm=20;w.max_mm=2000;w.min_incidence=.8;w.max_discrepancy=100;w.max_speed=0;w.stable_spread_mm=2;
 // Four wall normals and rotated nonzero offsets, both coordinates preserved correctly.
 for(int h:{0,90,180,270}){w.x_axis=h==90||h==270;w.coordinate=50;w.direction=(h==0||h==90)?1:-1;
  auto r=wallCorrection({0,0,float(h)},g,w,rs,130,0,0,true,false);CHECK(r);double theta=h*radians;double offset=w.x_axis?2*std::cos(theta)+3*std::sin(theta):-2*std::sin(theta)+3*std::cos(theta);double beam=w.x_axis?std::sin(theta):std::cos(theta);
  CHECK(near(w.x_axis?r.pose.x:r.pose.y,50-offset-10*beam));CHECK(near(w.x_axis?r.pose.y:r.pose.x,0));CHECK(r.pose.heading==h);
 }
 w.x_axis=true;w.direction=1;g.yaw=-90;auto left180=wallCorrection({0,0,180},g,w,rs,130,0,0,true,false);CHECK(left180);CHECK(near(left180.pose.x,42));
 CHECK(!wallCorrection({0,0,180},g,w,rs,500,0,0,true,false));CHECK(!wallCorrection({0,0,180},g,w,rs,130,0,0,true,true));
 auto bad=rs;bad[0].device=false;CHECK(!wallCorrection({0,0,180},g,w,bad,130,0,0,true,false));bad=rs;bad[1].mm=9999;CHECK(!wallCorrection({0,0,180},g,w,bad,130,0,0,true,false));bad=rs;bad[1].mm=300;CHECK(!wallCorrection({0,0,180},g,w,bad,130,0,0,true,false));
 g.lift_mounted=true;CHECK(!wallCorrection({0,0,180},g,w,rs,130,0,0,false,false));CHECK(!wallCorrection({0,0,180},g,w,rs,130,0,10,true,false));g.lift_mounted=false;g.calibrated=false;CHECK(!wallCorrection({0,0,180},g,w,rs,130,0,0,true,false));
 g.calibrated=true;CHECK(!wallCorrection({0,0,180},g,w,rs,130,1,0,true,false));
 w.max_discrepancy=1;CHECK(!wallCorrection({0,0,180},g,w,rs,130,0,0,true,false));w.max_discrepancy=100;
 w.direction=-1;CHECK(!wallCorrection({0,0,180},g,w,rs,130,0,0,true,false));w.direction=1;
 bad=rs;bad[0].timestamp=bad[1].timestamp;CHECK(!wallCorrection({0,0,180},g,w,bad,130,0,0,true,false));
 bad=rs;bad[0].error=5;CHECK(!wallCorrection({0,0,180},g,w,bad,130,0,0,true,false));
 g.x=NAN;CHECK(!wallCorrection({0,0,180},g,w,rs,130,0,0,true,false));g.x=2;
 c.reset(7);CHECK(c.accept(7,0,true));CHECK(!c.accept(7,79,true));CHECK(c.accept(7,80,true));
 Dock d;CHECK(docking(d,rs[0],130,0,0,false)==DockDecision::planned_odometry);d.required=true;CHECK(docking(d,rs[0],130,0,0,false)==DockDecision::abort);
 d.qualified=d.target_visible=true;d.target_mm=254;d.tolerance_mm=5;d.min_mm=20;d.max_mm=1000;d.travel_limit=5;d.speed=20;d.timeout=1000;
 CHECK(docking(d,rs[0],130,0,0,true)==DockDecision::arrived);CHECK(docking(d,rs[0],130,1000,0,true)==DockDecision::abort);CHECK(docking(d,rs[0],130,0,5,true)==DockDecision::abort);
 auto ss=stages();auto p=plan(ss);CHECK(!validate(p));Fake f;auto result=execute(p,f);if(!result)std::printf("execution failure=%s stage=%zu\n",result.error,result.command);CHECK(result);CHECK(f.opens==3&&f.finish_count==1&&!f.active);CHECK(f.closes==2&&f.min_claw_gap>=100&&f.t-f.last_claw_at>=100);
 auto preload=stages();preload.resize(3);auto pre=plan(preload);pre.preload_only=true;pre.stack={};pre.collection_lift=pre.safe_retreat_lift=unknown;pre.goal_retreat_before_lower=pre.goal_retreat_before_turn=pre.extraction_before_raise=pre.extraction_before_turn=unknown;Fake preFake;CHECK(!validate(pre)&&execute(pre,preFake)&&preFake.opens==1);pre.preload_only=false;CHECK(validate(pre));
 auto noDwell=ss;noDwell[0].claw_dwell_ms=0;auto noDwellPlan=plan(noDwell);Fake refused;CHECK(!execute(noDwellPlan,refused)&&refused.begin_count==0);
 constexpr auto authored=author::score({2,3,90},10,100,1000);static_assert(authored.action==Action::score_open&&authored.target.heading==90&&authored.claw_dwell_ms==100);
 Fake locked;auto q=p;q.qualified=false;CHECK(!execute(q,locked));CHECK(locked.begin_count==0);
 Fake handoff;handoff.clear=false;CHECK(!execute(p,handoff));CHECK(handoff.failure=="stage timeout"&&handoff.finish_count==1&&!handoff.active);
 Fake service;service.fail_service=true;CHECK(!execute(p,service));CHECK(service.finish_count==1);
 Fake stationary;stationary.bad_stop=true;CHECK(!execute(p,stationary));CHECK(stationary.opens==0);
 Fake heading;heading.bad_heading=true;CHECK(!execute(p,heading));CHECK(heading.opens==0);
 Fake lift;lift.bad_lift=true;CHECK(!execute(p,lift));CHECK(lift.opens==0);
 Fake release;release.reject_open=true;CHECK(!execute(p,release));CHECK(release.opens==0&&release.finish_count==1);
 Fake deadline;q=p;q.deadline=500;for(auto& s:ss)s.timeout=500;CHECK(!execute(q,deadline));CHECK(deadline.finish_count==1);ss=stages();p=plan(ss);
 ss[3].target.y=-1;ss[4].timeout=500;Fake shortretreat;CHECK(!execute(p,shortretreat));CHECK(shortretreat.failure=="goal retreat clearance not established");ss=stages();p=plan(ss);
 ss[7].action=Action::wall_checkpoint;CHECK(validate(p));ss=stages();p=plan(ss);
 q=p;q.second_enabled=true;q.second_qualified=true;q.second_start=8;q.second_measured_ms=4000;q.second_margin_ms=1000;CHECK(secondCycleAllowed(q,9000));CHECK(!secondCycleAllowed(q,11000));q.second_qualified=false;CHECK(!secondCycleAllowed(q,0));CHECK(validate(q));
 Fake beginfail;beginfail.fail_begin=true;CHECK(!execute(p,beginfail));CHECK(beginfail.finish_count==1);
 // Replace the separate second raise with a progress-triggered straight transit.
 ss=stages();ss.erase(ss.begin()+9);auto& transit=ss[9];transit.action=Action::transit_raise;
 transit.entry_lift=0;transit.lift=10;transit.clearance=8;transit.trigger=2;
 // Synthetic overlap continues away from the loader rather than crossing its clearance zone again.
 transit.target={0,-16,0};transit.reverse=true;ss[10].target=transit.target;p=plan(ss);
 Fake overlap;auto rr=execute(p,overlap);if(!rr)std::printf("overlap failure=%s stage=%zu\n",rr.error,rr.command);CHECK(rr);CHECK(overlap.lifts==3&&overlap.opens==3);
 Fake loss;loss.loss_after_raise=true;CHECK(!execute(p,loss));CHECK(loss.failure=="loader extraction clearance not established"&&loss.finish_count==1);
 ss=stages();p=plan(ss);ss[8].target.y=-5;ss[9].timeout=500;
 Fake extraction;CHECK(!execute(p,extraction));CHECK(extraction.failure=="loader extraction clearance not established");
 ss=stages();p=plan(ss);ss[10].clearance=11;Fake clearance;CHECK(!execute(p,clearance));CHECK(clearance.failure=="travel lift clearance lost");
 ss=stages();p=plan(ss);auto& ds=ss[10];ds.action=Action::dock;ds.docking=d;ds.docking.stable_spread_mm=10;ds.docking.travel_limit=10;
 Fake required;CHECK(!execute(p,required));CHECK(required.failure=="docking target not observed before native return");
 Fake missing;missing.bad_range=true;CHECK(!execute(p,missing));CHECK(missing.failure=="required docking feedback/bound");
 ds.docking.required=false;Fake fallback;fallback.bad_range=true;CHECK(execute(p,fallback));CHECK(fallback.opens==3);
 // Native stop drains before subsequent release; a sensor arrival at the wrong
 // XY is not permission to open the claw.
 ds.docking.required=true;Fake early;early.near_range=true;CHECK(!execute(p,early));CHECK(early.stop_count==1&&early.opens==2);
 // A second cycle boundary must follow two full scores, and must be skipped
 // completely if its measured duration plus margin will not fit.
 ss=stages();const unsigned boundary=ss.size();
 auto extra=stages();ss.insert(ss.end(),extra.begin()+3,extra.end());p=plan(ss);
 p.second_start=boundary;p.second_enabled=p.second_qualified=true;p.second_measured_ms=14000;p.second_margin_ms=500;
 Fake no_partial;CHECK(execute(p,no_partial));CHECK(no_partial.opens==3);
 auto invalid=ss;invalid[7].action=Action::move;auto invalid_plan=plan(invalid);CHECK(validate(invalid_plan));
 auto sequence=stages();sequence[7]=action(Action::lift,{},10);auto sequence_plan=plan(sequence);CHECK(validate(sequence_plan));
 sequence=stages();sequence[5]=action(Action::wall_checkpoint);sequence_plan=plan(sequence);CHECK(validate(sequence_plan));
 robot::auton::NativeStationarity ns;CHECK(!robot::auton::stationaryFeedback(ns));ns.authorized=ns.feedback_valid=true;ns.motion_active=false;CHECK(robot::auton::stationaryFeedback(ns));ns.rpm[2]=NAN;CHECK(!robot::auton::stationaryFeedback(ns));
 // Explicit field pickups must not require a Match Loader human-clear signal.
 auto field=stages();field[6]=author::fieldCollectionClose({0,-4,0},0,100,1000);field.erase(field.begin()+7);
 auto fp=plan(field);Fake unqualifiedField;CHECK(validate(fp)&&!execute(fp,unqualifiedField)&&unqualifiedField.begin_count==0);
 fp.field_pickup_qualified=true;Fake fieldRun;fieldRun.clear=false;CHECK(!validate(fp));CHECK(execute(fp,fieldRun));
 CHECK(fieldRun.loader_calls==0&&fieldRun.opens==3&&fieldRun.closes==2&&fieldRun.reports==field.size()&&fieldRun.failed_reports==0);
 auto wrongField=field;wrongField[0].collection_source=CollectionSource::field_stack;auto wrongPlan=plan(wrongField);wrongPlan.field_pickup_qualified=true;CHECK(validate(wrongPlan));
 wrongField=field;wrongField.insert(wrongField.begin()+7,action(Action::loader_handoff));wrongPlan=plan(wrongField);wrongPlan.field_pickup_qualified=true;CHECK(validate(wrongPlan));
 auto tooShort=field;tooShort[7].target.y=-5;auto shortPlan=plan(tooShort);shortPlan.field_pickup_qualified=true;Fake shortField;CHECK(!execute(shortPlan,shortField));CHECK(shortField.loader_calls==0&&shortField.failed_reports==1&&shortField.finish_count==1);
 // Legacy loader route must still wait on an explicit human-clear signal.
 auto legacy=stages();auto legacyPlan=plan(legacy);legacyPlan.field_pickup_qualified=true;Fake legacyRun;legacyRun.clear=false;CHECK(!execute(legacyPlan,legacyRun));CHECK(legacyRun.loader_calls>0&&legacyRun.failed_reports==1);
 // A qualified optional field cycle can score a third time in the synthetic model.
 auto three=field;const auto fieldBoundary=three.size();three.insert(three.end(),field.begin()+3,field.end());auto threePlan=plan(three);threePlan.field_pickup_qualified=true;threePlan.second_start=fieldBoundary;threePlan.second_enabled=threePlan.second_qualified=true;threePlan.second_measured_ms=4000;threePlan.second_margin_ms=500;Fake threeRun;threeRun.clear=false;CHECK(!validate(threePlan));CHECK(execute(threePlan,threeRun));CHECK(threeRun.opens==5&&threeRun.closes==3&&threeRun.loader_calls==0&&threeRun.reports==three.size());
 auto skipPlan=threePlan;skipPlan.second_measured_ms=14000;Fake skipRun;CHECK(execute(skipPlan,skipRun));CHECK(skipRun.opens==3&&skipRun.reports==fieldBoundary);
 // A separate third scoring profile does not change legacy two-profile behavior.
 auto different=three;different[different.size()-3].lift=20;different.back().lift=20;
 auto differentPlan=threePlan;differentPlan.stages=different.data();differentPlan.separate_third_profile=true;differentPlan.third={1,20,20};
 Fake differentRun;CHECK(!validate(differentPlan));CHECK(execute(differentPlan,differentRun));CHECK(differentRun.opens==5);
 auto wrongProfile=differentPlan;wrongProfile.separate_third_profile=false;CHECK(validate(wrongProfile));wrongProfile=differentPlan;wrongProfile.third={};CHECK(validate(wrongProfile));wrongProfile=fp;wrongProfile.separate_third_profile=true;CHECK(validate(wrongProfile));
 constexpr robot::override_author::MotionProfile preset{.straight_speed=25,.turn_speed=30,.pose={.lead=.7f,.maxSpeed=45}};
 constexpr auto profileStraight=robot::override_author::straight({0,0,0},{0,10,0},1000,preset,.5,0);
 static_assert(profileStraight.speed==25);constexpr auto profileTurn=robot::override_author::turn({0,0,90},1000,preset,0);static_assert(profileTurn.speed==30);
 constexpr auto profilePose=robot::override_author::boomerang({0,0,0},{0,10,0},1000,preset,{},true);static_assert(profilePose.navigation.motion.maxSpeed==45&&!profilePose.navigation.motion.forwards);
 constexpr robot::override_author::Profiles unsetProfiles{};CHECK(!std::isfinite(unsetProfiles.fast_transit.straight_speed));CHECK(!std::isfinite(unsetProfiles.precision.pose.maxSpeed));
 constexpr auto transitBuilder=author::transitRaise({0,0,0},{0,10,0},1000,20,.5,0,10,8,2);static_assert(transitBuilder.action==Action::transit_raise&&transitBuilder.trigger==2&&transitBuilder.entry_lift==0);
 // Skills is explicit and independently qualified; the existing match deadline remains 15 seconds.
 std::vector<Stage> skill=field;std::array<CycleBudget,3> skillBudgets{};
 for(unsigned i=0;i<skillBudgets.size();++i){skillBudgets[i]={unsigned(skill.size()),8000,500};skill.insert(skill.end(),field.begin()+3,field.end());}
 for(auto& stage:skill)stage.timeout=2500;
 const std::array<ScoreProfile,5> profiles{{{1,10,10},{1,10,10},{1,10,10},{1,10,10},{1,10,10}}};
 auto sp=plan(skill);sp.deadline=60000;sp.skills=true;sp.field_pickup_qualified=true;sp.skills_profiles=profiles.data();sp.skills_score_count=profiles.size();sp.skills_cycles=skillBudgets.data();
 // There are four cycles after preload, including the first stack in field.
 std::array<CycleBudget,4> budgets{{{3,8000,500},skillBudgets[0],skillBudgets[1],skillBudgets[2]}};
 sp.skills_cycles=budgets.data();sp.skills_cycle_count=budgets.size();
 Fake skillLocked;CHECK(validate(sp)&&!execute(sp,skillLocked)&&skillLocked.begin_count==0);
 sp.skills_qualified=true;CHECK(!validate(sp));Fake skillRun;skillRun.motion_ms=1000;skillRun.clear=false;CHECK(execute(sp,skillRun));
 CHECK(skillRun.opens==9&&skillRun.closes==5&&skillRun.t>15000&&skillRun.t<60000&&skillRun.loader_calls==0&&skillRun.reports==skill.size());
 auto match=sp;match.skills=false;CHECK(validate(match));match=plan(field);match.deadline=60000;CHECK(validate(match));
 auto broken=sp;broken.deadline=60001;CHECK(validate(broken));broken=sp;broken.skills_score_count=4;CHECK(validate(broken));broken=sp;broken.skills_cycle_count=0;CHECK(validate(broken));
 auto malformed=budgets;malformed[0].stage=4;broken=sp;broken.skills_cycles=malformed.data();CHECK(validate(broken));
 malformed=budgets;malformed[1].measured_ms=0;broken=sp;broken.skills_cycles=malformed.data();CHECK(validate(broken));
 malformed=budgets;malformed[1].measured_ms=59000;broken=sp;broken.skills_cycles=malformed.data();CHECK(!validate(broken));Fake skillSkip;skillSkip.motion_ms=1000;CHECK(execute(broken,skillSkip));CHECK(skillSkip.opens==3&&skillSkip.reports==budgets[1].stage);
 CHECK(cycleFits(60000,50000,{3,9000,1000}));CHECK(!cycleFits(60000,50001,{3,9000,1000}));CHECK(!cycleFits(60000,60000,{3,1,1}));CHECK(!cycleFits(60000,0,{3,0xffffffffu,1}));
 auto lateBoundary=threePlan;lateBoundary.second_start=fieldBoundary+1;CHECK(validate(lateBoundary));
 auto badAction=field;badAction[1].action=static_cast<Action>(255);auto badActionPlan=plan(badAction);badActionPlan.field_pickup_qualified=true;Fake badActionRun;CHECK(validate(badActionPlan)&&!execute(badActionPlan,badActionRun)&&badActionRun.begin_count==0);
 std::printf("PASS Pinnacle offline checks=%d (synthetic fixtures, no physical qualification)\n",checks);
}
