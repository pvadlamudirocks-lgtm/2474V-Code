#include "continuity.hpp"
#include "pinnacle_offline.hpp"
#include <algorithm>
namespace robot::pinnacle {
auton::Result execute(const Plan& plan,Port& p){
 if(const auto error=validate(plan))return {error,0};
 // Scope guard is installed before acquisition, including partial begin failure.
 const char* failure="startup rejected";struct Cleanup{Port& p;const char*& e;~Cleanup(){p.finish(e);}} cleanup{p,failure};
 if(!p.begin())return {failure,0};
 const unsigned begun=p.now();auton::Sample sample{};
 auto service=[&](){return p.now()-begun<plan.deadline&&p.service(sample)&&sample.lift_ok&&finite(sample.pose)&&std::isfinite(sample.lift);};
 auto at=[&](Pose target){return std::hypot(sample.pose.x-target.x,sample.pose.y-target.y)<=plan.xy_tolerance&&std::abs(headingError(sample.pose.heading,target.heading))<=plan.heading_tolerance;};
 // Permit the existing lift controller to establish its home settling window.
 unsigned stable=0;bool stationary=false;
 for(;;){
  if(!service()||std::abs(sample.lift)>plan.lift_tolerance||p.now()-begun>=1000)return {failure="startup feedback/home timeout",0};
  if(!sample.moving&&p.stationary()&&sample.settled){if(!stationary){stationary=true;stable=p.now();}if(p.now()-stable>=plan.stable_ms)break;}else stationary=false;
  p.delay10();
 }
 if(!p.setPose(plan.start))return {failure="start frame rejected",0};
 bool after_score=false,after_loader=false,has_scored=false;Pose scored{},loader{};
 NavigationState navigation_state{};
 for(unsigned i=0;i<plan.count;++i){
  if(i==plan.second_start&&i&&!secondCycleAllowed(plan,p.now()-begun))break; // never start a partial optional cycle
  if(plan.skills){bool fits=true;for(unsigned j=0;j<plan.skills_cycle_count;++j)if(plan.skills_cycles[j].stage==i)fits=cycleFits(plan.deadline,p.now()-begun,plan.skills_cycles[j]);if(!fits)break;}
  const Stage& s=plan.stages[i];p.stage(100+int(i));const unsigned started=p.now();
  p.configureStage(s);
  // Emit bounded observational timing on every started stage; no actuator authority.
  const char* stage_error="stage interrupted";
  struct StageReport{Port& port;unsigned i;const Stage& stage;unsigned started;const char*& error;
   ~StageReport(){port.stageResult(i,stage,port.now()-started,error);}} report{p,i,s,started,stage_error};
  if(s.action==Action::navigate){
   if(const auto error=navigate(s,plan,p,begun,navigation_state,after_score,scored,after_loader,loader)){if(has_scored)continuity::ledger.note(continuity::Code::second_cycle_abandoned,p.now(),continuity::Effect::local);failure=stage_error=error;return {error,i};}
   stage_error=nullptr;continue;
  }
  bool dispatched=false,raised=false,seen_motion=false,done=false,stable_active=false;unsigned stable_at=0,claw_at=0;
  std::array<Range,3> dock_history{};unsigned dock_samples=0;bool dock_arrived=false;
  auto fail=[&](const char* e){if(has_scored)continuity::ledger.note(continuity::Code::second_cycle_abandoned,p.now(),continuity::Effect::local);failure=stage_error=e;return auton::Result{e,i};};
  for(;;){
   if(!service())return fail("service/shared deadline");
   if(p.now()-started>=s.timeout)return fail("stage timeout");
   const bool stopped=!sample.moving&&p.stationary();
   const bool lift_at=sample.settled&&std::isfinite(s.lift)&&std::abs(sample.lift-s.lift)<=plan.lift_tolerance;
   if((!dispatched||s.action==Action::lift||raised)&&(s.action==Action::lift||s.action==Action::transit_raise||s.action==Action::turn)){
    if(after_score&&!clearanceNow(scored,sample.pose,s.action==Action::turn?plan.goal_retreat_before_turn:plan.goal_retreat_before_lower,plan.xy_tolerance,s.goal_clear_region))return fail("goal retreat clearance not established");
    if(after_loader&&!clearanceNow(loader,sample.pose,s.action==Action::turn?plan.extraction_before_turn:plan.extraction_before_raise,plan.xy_tolerance,s.loader_clear_region))return fail("loader extraction clearance not established");
   }
   const auto rel=relative(s.from,sample.pose,180,1e6);
   const auto path=relative(s.from,s.target,180,1e6);
   const double travelled=std::hypot(sample.pose.x-s.from.x,sample.pose.y-s.from.y);
   switch(s.action){
   case Action::navigate:return fail("unexpected navigation dispatch"); // handled above
   case Action::close:
    if(!stopped)return fail("close requires stationary drive");
    if(has_scored){
     if(!at(s.target)||!lift_at)return fail("collection clamp pose/heading/lift");
     if(!stable_active){stable_active=true;stable_at=p.now();}
     if(p.now()-stable_at<plan.stable_ms)break;
     if(!dispatched&&!p.closeAt(s.target,s.lift,plan.xy_tolerance,plan.heading_tolerance,plan.lift_tolerance))return fail("collection clamp hardware gate");
    }else if(!dispatched&&!p.claw(false))return fail("close rejected");
    if(!dispatched){dispatched=true;claw_at=p.now();}
    done=p.now()-claw_at>=s.claw_dwell_ms;
    // A field stack has no Match Loader handoff. Preserve the same measured
    // extraction/turn/raise clearance gates using the actual completed clamp pose.
    if(done&&has_scored&&s.collection_source==CollectionSource::field_stack){
      after_loader=true;after_score=false;loader=sample.pose;
    }
    break;
   case Action::loader_handoff:
    if(!stopped)return fail("motion during loader handoff");
    done=p.loaderClear();if(done){after_loader=true;after_score=false;loader=sample.pose;}break; // no unqualified timed fallback
   case Action::score_open:case Action::collection_open:
    if(!at(s.target)||!lift_at||!stopped)return fail("release pose/heading/lift/stationarity");
    if(!stable_active){stable_active=true;stable_at=p.now();}
    if(p.now()-stable_at>=plan.stable_ms){
     if(!dispatched){
      if(!p.openAt(s.target,s.lift,plan.xy_tolerance,plan.heading_tolerance,plan.lift_tolerance))return fail("release rejected");
      dispatched=true;claw_at=p.now();
     }
     done=p.now()-claw_at>=s.claw_dwell_ms;
     if(done&&s.action==Action::score_open){continuity::ledger.note(continuity::Code::first_score,p.now(),continuity::Effect::milestone);after_score=true;has_scored=true;after_loader=false;scored=sample.pose;}
    }break;
   case Action::wall_checkpoint:
    if(!stopped)return fail("wall checkpoint requires stationary drive");
    if(!p.checkpoint(s,sample))return fail("checkpoint read/ownership failure");
    done=true;break;
   case Action::lift:
    if(!stopped)return fail("standalone lift requires stationary drive");
    if(!dispatched){if(!p.lift(s.lift,s.timeout))return fail("lift rejected");dispatched=true;}
    done=lift_at;break;
   case Action::move:case Action::turn:case Action::transit_raise:case Action::dock:{
    const bool turn=s.action==Action::turn;
    if(s.action!=Action::transit_raise&&(!sample.settled||sample.lift<s.clearance))return fail("travel lift clearance lost");
    if(s.action==Action::transit_raise&&std::abs(headingError(sample.pose.heading,s.from.heading))>plan.heading_tolerance)return fail("transit heading corridor lost");
    if(!turn){
     // A surveyed straight corridor; lifting must never continue after clearance is lost.
     const double length=std::hypot(s.target.x-s.from.x,s.target.y-s.from.y);
     const double ux=(s.target.x-s.from.x)/length,uy=(s.target.y-s.from.y)/length;
     const double dx=sample.pose.x-s.from.x,dy=sample.pose.y-s.from.y;
     const double along=dx*ux+dy*uy,cross=dx*uy-dy*ux;
     if(!std::isfinite(along)||std::abs(cross)>s.corridor||along< -plan.xy_tolerance||along>length+plan.xy_tolerance)return fail("surveyed corridor lost");
     if(s.action==Action::transit_raise&&raised&&(along<s.trigger||sample.lift<s.entry_lift-plan.lift_tolerance))return fail("lift clearance lost");
     if(s.action==Action::transit_raise&&!raised&&dispatched&&sample.moving&&along>=s.trigger){
      if(!p.lift(s.lift,std::min(s.timeout,plan.deadline-(p.now()-begun))))return fail("concurrent lift rejected");
      raised=true;
     }
    }
    if(s.action==Action::dock){
     if(dock_arrived){
      if(s.docking.required&&docking(s.docking,p.range(s.sensor),p.now(),p.now()-started,travelled,p.geometryValid(s.sensor,sample.lift))!=DockDecision::arrived)return fail("docking feedback lost during stop");
      if(stopped){if(!stable_active){stable_active=true;stable_at=p.now();}done=p.now()-stable_at>=plan.stable_ms;}else stable_active=false;
      break;
     }
     const auto reading=p.range(s.sensor);
     dock_history[dock_samples%3]=reading;++dock_samples;
     bool consistent=dock_samples>=3;
     int lo=2001,hi=0;for(const auto& r:dock_history){consistent&=r.valid&&r.device&&!r.error&&p.now()-r.timestamp<=s.docking.max_age_ms;lo=std::min(lo,r.mm);hi=std::max(hi,r.mm);}
     consistent&=hi-lo<=s.docking.stable_spread_mm;
     if(dock_samples<3){p.delay10();continue;}
     const auto decision=docking(s.docking,reading,p.now(),p.now()-started,travelled,consistent&&sample.settled&&p.geometryValid(s.sensor,sample.lift));
     if(decision==DockDecision::abort)return fail("required docking feedback/bound");
     if(decision==DockDecision::arrived){p.stopMotion();dock_arrived=true;break;}
     // Optional invalid sensor uses only the already surveyed bounded odometry target.
    }
    if(!dispatched){
     if(!stopped)return fail("motion entry stationarity");
     if(!turn&&std::hypot(sample.pose.x-s.from.x,sample.pose.y-s.from.y)>plan.xy_tolerance)return fail("motion entry pose");
     if(s.action==Action::transit_raise&&(!rel.valid||!path.valid||!sample.settled||std::abs(sample.lift-s.entry_lift)>plan.lift_tolerance))return fail("transit entry/lift");
     const unsigned timeout=std::min(s.timeout,plan.deadline-(p.now()-begun));
     const auto command=turn?auton::turnToHeading(s.target.heading,timeout,{.maxSpeed=int(s.speed)}):auton::moveToPoint(s.target,timeout,{.forwards=!s.reverse,.maxSpeed=float(s.speed)});
     if(!p.motion(command))return fail("motion rejected");
     dispatched=true;
    }else{
     seen_motion|=sample.moving;
     if(!sample.moving&&p.now()-started>=100){
      if(s.action==Action::dock&&s.docking.required)return fail("docking target not observed before native return");
      if(!seen_motion||!at(s.target))return fail("native return outside endpoint/heading tolerance");
      if(s.action==Action::transit_raise&&(!raised||sample.lift<s.clearance))return fail("lift clearance not reached");
      if(stopped&&(s.action!=Action::transit_raise||lift_at)){
       if(!stable_active){stable_active=true;stable_at=p.now();}done=p.now()-stable_at>=plan.stable_ms;
      }else stable_active=false;
     }
    }break;
   }
   }
   if(p.now()-begun>=plan.deadline||p.now()-started>=s.timeout)return fail("deadline after stage operation");
   if(done){stage_error=nullptr;break;}
   p.delay10();
  }
 }
 failure=nullptr;return {};
}
}
