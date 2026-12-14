#include "pinnacle_offline.hpp"
#include "robot_geometry.hpp"
#include <algorithm>
namespace robot::pinnacle {
const SensorGeometry* frontGeometry(const std::array<SensorGeometry,3>& profiles,FrontProfile profile,double lift,double velocity,bool settled){
 const int i=static_cast<int>(profile)-1;if(i<0||i>=3)return nullptr;
 const auto& g=profiles[i];
 if(!g.calibrated||!g.lift_mounted||!settled||!std::isfinite(lift)||!std::isfinite(velocity)||
 !std::isfinite(g.x)||!std::isfinite(g.y)||!std::isfinite(g.yaw)||!std::isfinite(g.lift)||!std::isfinite(g.lift_tolerance)||g.lift_tolerance<0||
 !std::isfinite(g.max_lift_velocity)||g.max_lift_velocity<0||std::abs(velocity)>g.max_lift_velocity||std::abs(lift-g.lift)>g.lift_tolerance)return nullptr;
 return &g;
}
Relative relative(Pose a,Pose b,double ht,double lt){
 Relative r;if(!finite(a)||!finite(b)||!std::isfinite(ht)||!std::isfinite(lt)||ht<0||lt<0)return r;
 const double h=a.heading*radians,dx=b.x-a.x,dy=b.y-a.y;
 r.forward=dx*std::sin(h)+dy*std::cos(h);r.right=dx*std::cos(h)-dy*std::sin(h);
 r.heading=headingError(b.heading,a.heading);r.valid=true;
 r.straight=std::abs(r.heading)<=ht&&std::abs(r.right)<=lt;return r;
}
const char* modeName(Mode m){
 static const char* names[]{"off","gap_preload","gap_stack","goal_before_lower","goal_before_turn",
 "loader_extraction","loader_before_raise","loader_before_turn","lift_positions","raise_unloaded",
 "lower_unloaded","raise_loaded","lower_loaded","claw_open","claw_close","loader_clear","sensor_distance"};
 unsigned i=static_cast<unsigned>(m);return i<17?names[i]:"invalid";
}
bool movingEvent(Mode m){return m>=Mode::raise_unloaded&&m<=Mode::loader_clear;}
unsigned eventCount(Mode m){return m==Mode::lift_positions?6:m==Mode::sensor_distance?1:2;}
const char* eventName(Mode m,unsigned e){
 if(e>=eventCount(m))return "complete_retry_for_next_trial";
 if(m==Mode::lift_positions){static const char* n[]{"preload_clearance","stack_clearance","preload_score","stack_score","collection","safe_retreat"};return n[e];}
 if(m==Mode::sensor_distance)return "known_measured_distance";
 if(m==Mode::gap_preload||m==Mode::gap_stack)return e?"scoring_gap":"contact_or_measured_zero_gap";
 if(m==Mode::claw_open||m==Mode::claw_close)return e?"human_observed_complete":"command_observed";
 if(m==Mode::loader_clear)return e?"human_observed_loader_clear":"clamped_stack";
 if(movingEvent(m))return e?"human_observed_complete":"motion_start";
 return e?"clear_before_named_action":"reference_pose";
}
Correction wallCorrection(Pose p,const SensorGeometry& g,const Wall& w,const std::array<Range,3>& rs,
 unsigned now,double speed,double lift,bool settled,bool blocked){
 Correction out{p,"unconfigured geometry/wall"};
 if(!w.configured||!g.calibrated||!finite(p)||!std::isfinite(g.x)||!std::isfinite(g.y)||!std::isfinite(g.yaw))return out;
 if(!std::isfinite(w.coordinate)||!std::isfinite(w.direction)||std::abs(w.direction)!=1||
 !std::isfinite(w.min_mm)||!std::isfinite(w.max_mm)||w.min_mm<20||w.max_mm>2000||w.max_mm<w.min_mm||
 !std::isfinite(w.min_incidence)||w.min_incidence<=0||w.min_incidence>1||
 !std::isfinite(w.max_discrepancy)||w.max_discrepancy<=0||!std::isfinite(w.max_speed)||w.max_speed<0||
 !std::isfinite(w.stable_spread_mm)||w.stable_spread_mm<0||!w.max_age_ms)return out;
 out.reason="obstructed/unknown target";if(blocked||!w.unobstructed)return out;
 out.reason="speed/unqualified moving correction";
 if(!std::isfinite(speed)||std::abs(speed)>w.max_speed||(!w.moving_qualified&&std::abs(speed)>.05))return out;
 out.reason="lift geometry/state";
 if(g.lift_mounted&&(!settled||!std::isfinite(lift)||!std::isfinite(g.lift)||!std::isfinite(g.lift_tolerance)||g.lift_tolerance<0||std::abs(lift-g.lift)>g.lift_tolerance))return out;
 double total=0,lo=1e10,hi=0;unsigned previous=0;
 out.reason="invalid/stale/unstable range";
 for(unsigned i=0;i<rs.size();++i){const auto& r=rs[i];
  if(!r.device||!r.valid||r.error||r.mm<w.min_mm||r.mm>w.max_mm||r.confidence<w.min_confidence||
    now-r.timestamp>w.max_age_ms||(i&&(r.timestamp-previous==0||r.timestamp-previous>w.max_age_ms)))return out;
  previous=r.timestamp;lo=std::min(lo,double(r.mm));hi=std::max(hi,double(r.mm));total+=r.mm;
 }if(hi-lo>w.stable_spread_mm)return out;
 const double b=(p.heading+g.yaw)*radians;
 const auto sensor_offset=robot::geometry::rotateToField({g.x,g.y},p.heading);
 if(!sensor_offset){out.reason="invalid sensor transform";return out;}
 const double offset=w.x_axis?sensor_offset->x:sensor_offset->y;
 const double beam=w.x_axis?std::sin(b):std::cos(b);
 out.reason="wrong beam/incidence";if(beam*w.direction<w.min_incidence)return out;
 const double corrected=w.coordinate-offset-total/3./25.4*beam;
 out.reason="discrepancy";if(std::abs(corrected-(w.x_axis?p.x:p.y))>w.max_discrepancy)return out;
 if(w.x_axis)out.pose.x=corrected;else out.pose.y=corrected;
 if(!finite(out.pose)){out.pose=p;out.reason="nonfinite corrected pose";return out;}
 out.reason=nullptr;return out;
}
Correction shadowCorrection(Pose p,const SensorGeometry& geometry,const Wall& wall,const std::array<Range,3>& readings,unsigned now,double speed,double lift,bool settled,bool blocked){
 auto measured=geometry;
 if(!std::isfinite(measured.x)||!std::isfinite(measured.y)||!std::isfinite(measured.yaw))return {p,"unmeasured shadow geometry"};
 measured.calibrated=true; // isolated copy for simulation; original qualification stays false
 return wallCorrection(p,measured,wall,readings,now,speed,lift,settled,blocked);
}
DockDecision docking(const Dock& c,const Range& r,unsigned now,unsigned elapsed,double travel,bool geometry){
 auto fail=[&](){return c.required?DockDecision::abort:DockDecision::planned_odometry;};
 if(!c.qualified||!c.target_visible||!geometry||!std::isfinite(c.target_mm)||!std::isfinite(c.tolerance_mm)||c.tolerance_mm<=0||
 !std::isfinite(c.min_mm)||!std::isfinite(c.max_mm)||c.min_mm<20||c.max_mm>2000||c.target_mm<c.min_mm||c.target_mm>c.max_mm||
 !std::isfinite(c.travel_limit)||c.travel_limit<=0||!std::isfinite(c.speed)||c.speed<=0||c.speed>30||!c.timeout||!c.max_age_ms)return fail();
 if(!std::isfinite(travel)||travel<0||travel>=c.travel_limit||elapsed>=c.timeout)return DockDecision::abort;
 if(!r.device||!r.valid||r.error||r.confidence<c.min_confidence||now-r.timestamp>c.max_age_ms||r.mm<c.min_mm||r.mm>c.max_mm)return fail();
 if(r.mm<c.target_mm-c.tolerance_mm)return DockDecision::abort;
 return r.mm<=c.target_mm+c.tolerance_mm?DockDecision::arrived:DockDecision::advance;
}
bool cycleFits(unsigned deadline,unsigned elapsed,const CycleBudget& b){
 return b.measured_ms&&b.margin_ms&&elapsed<deadline&&b.measured_ms<deadline-elapsed&&b.margin_ms<=deadline-elapsed-b.measured_ms;
}
bool secondCycleAllowed(const Plan& p,unsigned elapsed){
 return p.second_enabled&&p.second_qualified&&p.second_measured_ms&&p.second_margin_ms&&elapsed<p.deadline&&
 p.second_measured_ms<p.deadline-elapsed&&p.second_margin_ms<=p.deadline-elapsed-p.second_measured_ms;
}
namespace {
const ScoreProfile& scoreProfile(const Plan& p,unsigned completed){
 return p.skills?p.skills_profiles[completed]:completed==0?p.preload:(completed>=2&&p.separate_third_profile?p.third:p.stack);
}
}
const char* validate(const Plan& p){
 if(!p.qualified||!p.frame_verified)return "route/frame not physically qualified";
 if(p.skills){
  if(!p.skills_qualified||p.preload_only||p.second_enabled||p.second_qualified||p.second_start||p.separate_third_profile||
     !p.skills_profiles||p.skills_score_count<1||p.skills_score_count>16||p.skills_cycle_count!=p.skills_score_count-1||
     (p.skills_cycle_count&&!p.skills_cycles))return "skills route/profiles/budgets not independently qualified";
  for(unsigned i=0;i<p.skills_cycle_count;++i){const auto& b=p.skills_cycles[i];
   if(!b.stage||b.stage>=p.count||(i&&b.stage<=p.skills_cycles[i-1].stage)||!cycleFits(p.deadline,0,b))return "invalid skills cycle boundary/budget";
  }
 }else if(p.skills_qualified||p.skills_profiles||p.skills_score_count||p.skills_cycles||p.skills_cycle_count)return "skills settings on match route";
 if(!finite(p.start)||!p.stages||!p.count||p.count>64||p.deadline==0||p.deadline>(p.skills?60000u:15000u)||p.stable_ms<200||
 !std::isfinite(p.xy_tolerance)||p.xy_tolerance<=0||p.xy_tolerance>1||!std::isfinite(p.heading_tolerance)||p.heading_tolerance<=0||p.heading_tolerance>3||
 !std::isfinite(p.lift_tolerance)||p.lift_tolerance<=0||p.lift_tolerance>4)return "invalid route limits";
 if(p.preload_only&&(p.second_enabled||p.second_start))return "preload diagnostic cannot include optional cycle";
 if(p.second_enabled&&(!p.second_start||p.second_start>=p.count||!secondCycleAllowed(p,0)))return "unqualified second cycle";
 if(!p.preload_only)for(double distance:{p.goal_retreat_before_lower,p.goal_retreat_before_turn,p.extraction_before_raise,p.extraction_before_turn})
  if(!std::isfinite(distance)||distance<=0)return "unmeasured retreat/extraction clearance";
 if(p.separate_third_profile&&(p.preload_only||!p.second_start))return "third score profile requires optional cycle boundary";
 for(unsigned profile_index=0;profile_index<(p.skills?p.skills_score_count:(p.preload_only?1u:(p.separate_third_profile?3u:2u)));++profile_index){
  const auto& profile=scoreProfile(p,profile_index);
  if(!std::isfinite(profile.gap)||profile.gap<=0||!std::isfinite(profile.clearance_lift)||profile.clearance_lift<0||profile.clearance_lift>400||
   !std::isfinite(profile.score_lift)||profile.score_lift<0||profile.score_lift>400)return "unmeasured scoring profile";
 }
 if(!p.preload_only)for(double lift:{p.collection_lift,p.safe_retreat_lift})if(!std::isfinite(lift)||lift<0||lift>400)return "unmeasured collection/retreat lift";
 bool closed=false,clear=false,collection_ready=false,field_clamped=false;unsigned scores=0;
 for(unsigned i=0;i<p.count;++i){const auto& s=p.stages[i];
  if(p.preload_only&&(s.action==Action::loader_handoff||s.action==Action::collection_open||scores))return "preload diagnostic must end at first score";
  if(p.preload_only&&(s.action==Action::wall_checkpoint||s.action==Action::dock))return "preload fallback must be independent of distance sensors";
  if(p.second_start==i&&i&&(scores!=2||closed||p.stages[i-1].action!=Action::score_open))return "optional cycle must start immediately after two complete scores";
  if(p.skills){
   if(scores>=p.skills_score_count)return "skills route must end at its final score";
   for(unsigned j=0;j<p.skills_cycle_count;++j)if(p.skills_cycles[j].stage==i&&
      (scores!=j+1||closed||p.stages[i-1].action!=Action::score_open))return "skills cycle must start immediately after completed score";
   if(i&&p.stages[i-1].action==Action::score_open&&(scores>p.skills_cycle_count||p.skills_cycles[scores-1].stage!=i))return "missing skills cycle boundary";
  }
  if(!s.timeout||s.timeout>p.deadline)return "invalid stage deadline";
  if(static_cast<unsigned>(s.action)>static_cast<unsigned>(Action::navigate))return "invalid stage action";
  if(s.collection_source!=CollectionSource::match_loader&&s.collection_source!=CollectionSource::field_stack)return "invalid collection source";
  if(s.collection_source==CollectionSource::field_stack&&(s.action!=Action::close||!scores||!p.field_pickup_qualified||p.preload_only))return "field pickup not independently qualified";
  if((s.action==Action::close||s.action==Action::score_open||s.action==Action::collection_open)&&(!s.claw_dwell_ms||s.claw_dwell_ms>=s.timeout||s.timeout-s.claw_dwell_ms<=p.stable_ms))return "unmeasured claw dwell or stage budget";
  if(s.action==Action::navigate){
   if(const char* e=validateNavigation(s))return e;
   if(closed&&scores&&!clear)return "loader clearance required before navigation";
   if(s.navigation.chain&&(i+1>=p.count||i+1==p.second_start||!chainCompatible(s,p.stages[i+1],p.xy_tolerance,p.heading_tolerance)))return "incompatible navigation chain";
  }
  if(s.action==Action::close&&scores&&(!finite(s.target)||!std::isfinite(s.lift)||s.lift!=p.collection_lift))return "unmeasured Match Loader clamp pose/lift";
  if(closed&&scores&&!clear&&(s.action==Action::move||s.action==Action::turn||s.action==Action::lift||s.action==Action::transit_raise||s.action==Action::dock||s.action==Action::score_open))return "loader clearance required before actuation";
  if(s.action==Action::close){if(closed||(scores&&!collection_ready))return "close requires valid collection phase";closed=true;
   field_clamped=scores&&s.collection_source==CollectionSource::field_stack;
   clear=field_clamped;collection_ready=false;}
  if(s.action==Action::loader_handoff){if(!closed||!scores||field_clamped)return "handoff requires clamped Match Loader stack after preload";clear=true;}
  if(s.action==Action::score_open){if(!closed||!finite(s.target)||!std::isfinite(s.lift)||s.lift!=scoreProfile(p,scores).score_lift)return "invalid score/profile";closed=false;++scores;}
  if(s.action==Action::collection_open&&(!scores||closed||!finite(s.target)))return "invalid collection phase";
  if(s.action==Action::collection_open&&s.lift!=p.collection_lift)return "collection target/profile mismatch";
  if(s.action==Action::collection_open)collection_ready=true;
  if(s.action==Action::move||s.action==Action::transit_raise||s.action==Action::dock){
   if(!finite(s.from)||!finite(s.target)||!std::isfinite(s.speed)||s.speed<=0||s.speed>60||!std::isfinite(s.corridor)||s.corridor<=0||std::hypot(s.target.x-s.from.x,s.target.y-s.from.y)<=0)return "unmeasured move/corridor";
   if(closed&&scores&&!clear)return "loader clearance required before extraction";
  }
  if(s.action==Action::turn&&(!finite(s.target)||!std::isfinite(s.speed)||s.speed<=0||s.speed>60))return "unmeasured turn";
  if((s.action==Action::move||s.action==Action::turn||s.action==Action::dock)&&(!std::isfinite(s.clearance)||s.clearance<0||s.clearance>400))return "unmeasured travel lift clearance";
  if(s.action==Action::lift||s.action==Action::transit_raise||s.action==Action::score_open||s.action==Action::collection_open){
   if(!std::isfinite(s.lift)||s.lift<0||s.lift>400)return "unmeasured lift target";
  }
  if(s.action==Action::transit_raise&&(!std::isfinite(s.trigger)||s.trigger<=0||s.trigger>=std::hypot(s.target.x-s.from.x,s.target.y-s.from.y)||!std::isfinite(s.clearance)||s.clearance<0||s.clearance>s.lift||!std::isfinite(s.entry_lift)||s.entry_lift<0||s.entry_lift>s.lift))return "unmeasured progress/clearance";
  if(s.action==Action::transit_raise&&!relative(s.from,s.target,.1,.05).straight)return "transit must be surveyed straight at fixed heading";
  if(s.action==Action::transit_raise&&s.lift<scoreProfile(p,scores).clearance_lift)return "transit target below calibrated clearance";
  if(s.action==Action::dock&&(!std::isfinite(s.docking.stable_spread_mm)||s.docking.stable_spread_mm<0||s.speed>30||s.speed>s.docking.speed))return "invalid docking speed/stability";
 }
 if(p.skills)return scores==p.skills_score_count&&!closed?nullptr:"skills score count/profile mismatch";
 if(p.preload_only)return scores==1?nullptr:"preload diagnostic requires one score";
 if(p.second_start>=p.count)return "optional cycle boundary outside route";
 return scores==(p.second_start?3u:2u)?nullptr:"route requires preload and one stack; optional stack requires explicit boundary";
}
}
