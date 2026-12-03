#include "pinnacle_offline.hpp"
#include <algorithm>
namespace robot::pinnacle {
bool validRegion(const Region& r){
 return r.qualified&&std::isfinite(r.min_x)&&std::isfinite(r.max_x)&&r.min_x<=r.max_x&&
 std::isfinite(r.min_y)&&std::isfinite(r.max_y)&&r.min_y<=r.max_y&&
 std::isfinite(r.heading)&&std::isfinite(r.heading_tolerance)&&r.heading_tolerance>=0&&r.heading_tolerance<=180;
}
bool inside(const Region& r,Pose p){return validRegion(r)&&finite(p)&&p.x>=r.min_x&&p.x<=r.max_x&&p.y>=r.min_y&&p.y<=r.max_y&&std::abs(headingError(p.heading,r.heading))<=r.heading_tolerance;}
namespace {
bool inRegions(const Region* regions,std::size_t count,Pose p){if(!regions||!count)return false;for(std::size_t i=0;i<count;++i)if(inside(regions[i],p))return true;return false;}
bool regionsValid(const Region* r,std::size_t n){if(!r||!n||n>64)return false;for(std::size_t i=0;i<n;++i)if(!validRegion(r[i]))return false;return true;}
}
PathProgress pathProgress(const Pose* path,std::size_t count,Pose p,double width){
 PathProgress result; if(!path||count<2||count>64||!finite(p)||!std::isfinite(width)||width<=0)return result;
 double total=0,best=1e100,at=0,offset=0;
 for(std::size_t i=1;i<count;++i){
  if(!finite(path[i-1])||!finite(path[i]))return result;
  const double dx=path[i].x-path[i-1].x,dy=path[i].y-path[i-1].y,len=std::hypot(dx,dy);
  if(len<.001)return result;
  const double f=std::clamp(((p.x-path[i-1].x)*dx+(p.y-path[i-1].y)*dy)/(len*len),0.,1.);
  const double distance=std::hypot(p.x-path[i-1].x-f*dx,p.y-path[i-1].y-f*dy);
  if(distance<best){best=distance;at=offset+f*len;}offset+=len;total+=len;
 }
 result={best<=width,at,at/total,best};return result;
}
bool authorizedMode(NativeAuthorization mode,bool diagnostic,bool field,ModeState s){
 if(!s.connected||s.disabled||!s.autonomous)return false;
 return mode==NativeAuthorization::diagnostic?diagnostic&&s.competition_switch&&!s.field:field&&s.field&&!s.competition_switch;
}
bool clearanceNow(Pose reference,Pose current,double distance,double lateral,const Region& alternative){
 if(alternative.qualified)return inside(alternative,current);
 const auto r=relative(reference,current,180,lateral);
 return r.valid&&std::isfinite(distance)&&distance>0&&std::abs(r.right)<=lateral&&-r.forward>=distance;
}
const char* validateNavigation(const Stage& s){
 const auto& n=s.navigation;const auto& m=n.motion;
 if(!n.qualified||!finite(s.from)||!finite(s.target)||!n.path||n.path_count<2||n.path_count>64||
 !std::isfinite(n.entry_tolerance)||n.entry_tolerance<=0||!regionsValid(n.regions,n.region_count))return "unqualified navigation/path/regions";
 if(!pathProgress(n.path,n.path_count,s.from,n.path_width).valid||!pathProgress(n.path,n.path_count,s.target,n.path_width).valid||
 std::hypot(n.path[0].x-s.from.x,n.path[0].y-s.from.y)>.01||std::hypot(n.path[n.path_count-1].x-s.target.x,n.path[n.path_count-1].y-s.target.y)>.01)return "navigation path endpoints";
 if(!std::isfinite(m.lead)||m.lead<0||m.lead>1||!std::isfinite(m.horizontalDrift)||m.horizontalDrift<0||
 !std::isfinite(m.maxSpeed)||m.maxSpeed<=0||m.maxSpeed>127||!std::isfinite(m.minSpeed)||m.minSpeed<0||m.minSpeed>m.maxSpeed||
 !std::isfinite(m.earlyExitRange)||m.earlyExitRange<0)return "invalid Boomerang parameters";
 if(!std::isfinite(n.entry_lift)||n.entry_lift<0||n.entry_lift>400||!std::isfinite(n.lift_target)||n.lift_target<0||n.lift_target>400)return "navigation lift targets";
 if(n.lift!=LiftTravel::hold&&(!std::isfinite(n.trigger_progress)||n.trigger_progress<0||n.trigger_progress>=1||!n.lift_timeout_ms||n.lift_timeout_ms>15000||!regionsValid(n.lift_regions,n.lift_region_count)))return "unqualified concurrent lift region/progress";
 if((n.lift==LiftTravel::raise&&n.lift_target<=n.entry_lift)||(n.lift==LiftTravel::lower&&n.lift_target>=n.entry_lift)||(n.lift==LiftTravel::hold&&n.lift_target!=n.entry_lift))return "navigation lift direction";
 if(n.chain&&(m.minSpeed<=0||m.earlyExitRange<=0))return "chain requires explicit early exit and minimum speed";
 if(!n.chain&&(m.minSpeed!=0||m.earlyExitRange!=0))return "final navigation segment must settle";
 return nullptr;
}
bool chainCompatible(const Stage& a,const Stage& b,double xy,double ht){
 if(a.action!=Action::navigate||b.action!=Action::navigate||!a.navigation.chain||validateNavigation(a)||validateNavigation(b))return false;
 const auto& x=a.navigation;const auto& y=b.navigation;
 return std::hypot(a.target.x-b.from.x,a.target.y-b.from.y)<=xy&&std::abs(headingError(a.target.heading,b.from.heading))<=ht&&
 x.motion.forwards==y.motion.forwards&&x.motion.minSpeed<=y.motion.maxSpeed&&x.motion.earlyExitRange<=y.entry_tolerance&&
 x.lift==y.lift&&x.lift_target==y.lift_target&&x.entry_lift==y.entry_lift&&x.lift_timeout_ms==y.lift_timeout_ms;
}
const char* navigate(const Stage& s,const Plan& plan,Port& p,unsigned begun,NavigationState& state,
                    bool after_score,Pose score,bool after_loader,Pose loader){
 const auto& n=s.navigation;const unsigned started=p.now();auton::Sample sample{};
 const bool inherited_lift=state.lift_running;
 bool dispatched=false,seen=false,raised=inherited_lift,stable=false;unsigned stable_at=0;
 unsigned lift_started=state.lift_started,lift_budget=state.lift_budget;
 for(;;){
  const unsigned elapsed=p.now()-begun,stage_elapsed=p.now()-started;
  if(elapsed>=plan.deadline||stage_elapsed>=s.timeout||!p.service(sample)||!sample.lift_ok||!finite(sample.pose)||!std::isfinite(sample.lift))return "navigation service/deadline";
  if(raised&&(!sample.settled||std::abs(sample.lift-n.lift_target)>plan.lift_tolerance)&&(!lift_budget||p.now()-lift_started>=lift_budget))return "concurrent lift deadline";
  const auto progress=pathProgress(n.path,n.path_count,sample.pose,n.path_width);
  if(!progress.valid||!inRegions(n.regions,n.region_count,sample.pose))return "navigation qualified region/path lost";
  if(raised&&(!inRegions(n.lift_regions,n.lift_region_count,sample.pose)||(!inherited_lift&&progress.fraction<n.trigger_progress)))return "concurrent lift clearance/progress lost";
  auto current_clear=[&](){
   if(after_score&&!clearanceNow(score,sample.pose,plan.goal_retreat_before_lower,plan.xy_tolerance,s.goal_clear_region))return false;
   if(after_loader&&!clearanceNow(loader,sample.pose,plan.extraction_before_raise,plan.xy_tolerance,s.loader_clear_region))return false;
   return true;
  };
  if(raised&&!current_clear())return "current mechanism clearance lost";
  if(!dispatched){
   if(after_score&&!clearanceNow(score,sample.pose,plan.goal_retreat_before_turn,plan.xy_tolerance,s.goal_clear_region))return "current goal clearance before curved navigation";
   if(after_loader&&!clearanceNow(loader,sample.pose,plan.extraction_before_turn,plan.xy_tolerance,s.loader_clear_region))return "current extraction clearance before curved navigation";
   if(sample.moving)return "previous native motion still active";
   if(!state.incoming_chain&&!p.stationary())return "navigation entry stationarity";
   if(std::hypot(sample.pose.x-s.from.x,sample.pose.y-s.from.y)>n.entry_tolerance||std::abs(headingError(sample.pose.heading,s.from.heading))>plan.heading_tolerance)return "navigation entry pose";
   if(!raised&&(!sample.settled||std::abs(sample.lift-n.entry_lift)>plan.lift_tolerance))return "navigation entry lift";
   if(!p.motion(auton::moveToPose(s.target,std::min(s.timeout,plan.deadline-elapsed),n.motion)))return "native Boomerang rejected";
   dispatched=true;
  }else{
   seen|=sample.moving;
   if(n.lift!=LiftTravel::hold&&!raised&&sample.moving&&progress.fraction>=n.trigger_progress&&inRegions(n.lift_regions,n.lift_region_count,sample.pose)){
    if(!current_clear())return "current clearance before concurrent lift";
    lift_started=p.now();lift_budget=std::min(n.lift_timeout_ms,plan.deadline-elapsed);
    if(!lift_budget||!p.lift(n.lift_target,lift_budget))return "concurrent lift rejected";
    raised=true;
   }
   if(n.lift==LiftTravel::hold&&(!sample.settled||std::abs(sample.lift-n.lift_target)>plan.lift_tolerance))return "navigation held lift drift";
   if(!sample.moving&&stage_elapsed>=10){
    if(!seen)return "native navigation never observed";
    const double xy=std::hypot(sample.pose.x-s.target.x,sample.pose.y-s.target.y);
    if(xy>(n.chain?n.motion.earlyExitRange:plan.xy_tolerance)||std::abs(headingError(sample.pose.heading,s.target.heading))>plan.heading_tolerance)return "navigation endpoint outside gate";
    if(n.lift!=LiftTravel::hold&&!raised)return "navigation ended before lift trigger";
    if(n.chain){state={true,raised,lift_started,lift_budget};return nullptr;} // no artificial stationary dwell
    const bool lift_ok=sample.settled&&std::abs(sample.lift-n.lift_target)<=plan.lift_tolerance;
    if(p.stationary()&&lift_ok){if(!stable){stable=true;stable_at=p.now();}if(p.now()-stable_at>=plan.stable_ms){state={};return nullptr;}}else stable=false;
   }
  }
  p.delay10();
 }
}
}
