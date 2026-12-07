#pragma once
#include "auton_commands.hpp"
#include "pinnacle_navigation.hpp"
#include <array>
#include <cmath>
#include <limits>

// Hardware-free calibration and qualification rules. No motor writer or task.
namespace robot::pinnacle {
using auton::Pose;
constexpr double unknown=std::numeric_limits<double>::quiet_NaN();
constexpr double radians=3.14159265358979323846/180.;
inline bool finite(Pose p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.heading);}
inline double headingError(double a,double b){return std::remainder(a-b,360.);}
struct Relative {double forward=unknown,right=unknown,heading=unknown;bool valid=false,straight=false;};
Relative relative(Pose first,Pose last,double heading_tolerance,double lateral_tolerance);

enum class Mode {off,gap_preload,gap_stack,goal_before_lower,goal_before_turn,
 loader_extraction,loader_before_raise,loader_before_turn,lift_positions,
 raise_unloaded,lower_unloaded,raise_loaded,lower_loaded,claw_open,claw_close,loader_clear,sensor_distance};
const char* modeName(Mode);
const char* eventName(Mode,unsigned event);
bool movingEvent(Mode);
unsigned eventCount(Mode);
struct Capture {
 unsigned session=0,trial=0,event=0,last=0,debounce_ms=80;bool seen=false;
 void reset(unsigned id){session=id;event=0;seen=false;++trial;}
 void retry(){event=0;seen=false;++trial;}
 bool accept(unsigned id,unsigned now,bool edge){
   if(!session||id!=session||!edge||(seen&&now-last<debounce_ms))return false;
   last=now;seen=true;return true;
 }
};
struct Range {
 int mm=-1,confidence=-1,size=-1,error=0;unsigned timestamp=0;
 bool device=false,valid=false;
 int distance_error=0,confidence_error=0,size_error=0;
 unsigned completed_at=0;
};
struct SensorGeometry {
 bool calibrated=false,lift_mounted=false;
 double x=unknown,y=unknown,yaw=unknown,lift=unknown,lift_tolerance=unknown;
 bool stack_visibility_qualified=false;
 double max_lift_velocity=unknown;
};
const SensorGeometry* frontGeometry(const std::array<SensorGeometry,3>&,FrontProfile,double lift,double velocity,bool settled);
struct Wall {
 bool configured=false,unobstructed=false,moving_qualified=false;
 bool x_axis=true; double coordinate=unknown,direction=unknown;
 double min_mm=unknown,max_mm=unknown,min_incidence=unknown,max_discrepancy=unknown,max_speed=unknown;
 double stable_spread_mm=unknown;int min_confidence=0;unsigned max_age_ms=200;
};
struct Correction {Pose pose{};const char* reason="not checked";explicit operator bool()const{return reason==nullptr;}};
Correction wallCorrection(Pose,const SensorGeometry&,const Wall&,const std::array<Range,3>&,
                         unsigned now,double speed,double lift,bool lift_settled,bool obstructed);
// Pure proposal only: never grants permission to apply it. Geometry measurement
// is independent of sensor performance qualification.
Correction shadowCorrection(Pose,const SensorGeometry&,const Wall&,const std::array<Range,3>&,
                          unsigned now,double speed,double lift,bool lift_settled,bool obstructed);
struct Dock {
 bool qualified=false,required=false,target_visible=false;
 double target_mm=unknown,tolerance_mm=unknown,min_mm=unknown,max_mm=unknown;
 double travel_limit=unknown,speed=unknown,stable_spread_mm=unknown;int min_confidence=0;unsigned timeout=0,max_age_ms=200;
};
enum class DockDecision {planned_odometry,advance,arrived,abort};
DockDecision docking(const Dock&,const Range&,unsigned now,unsigned elapsed,double travelled,bool geometry_valid);

// No implicit defaults for physical geometry. Stage timeouts include settling.
enum class Action {move,turn,lift,transit_raise,score_open,collection_open,close,
 loader_handoff,wall_checkpoint,dock,navigate};
enum class CollectionSource { match_loader, field_stack };
struct Stage {
 Action action=Action::move;Pose from{NAN,NAN,NAN},target{NAN,NAN,NAN};
 double lift=unknown,entry_lift=unknown,clearance=unknown,trigger=unknown,corridor=unknown,speed=unknown;
 bool reverse=false;unsigned timeout=0;int sensor=0;
 Wall wall{};Dock docking{};
 Navigation navigation{};
 Region goal_clear_region{},loader_clear_region{};
 FrontProfile front_profile=FrontProfile::none;
 unsigned claw_dwell_ms=0; // measured command-to-completion allowance, not a feedback sensor
 CollectionSource collection_source=CollectionSource::match_loader; // only meaningful on post-score close
};
struct ScoreProfile {double gap=unknown,clearance_lift=unknown,score_lift=unknown;};
struct CycleBudget {unsigned stage=0,measured_ms=0,margin_ms=0;};
struct Plan {
 bool qualified=false,frame_verified=false,second_enabled=false,second_qualified=false;
 Pose start{NAN,NAN,NAN};const Stage* stages=nullptr;unsigned count=0,second_start=0;
 unsigned deadline=15000,second_measured_ms=0,second_margin_ms=0;
 double xy_tolerance=unknown,heading_tolerance=unknown,lift_tolerance=unknown;
 double goal_retreat_before_lower=unknown,goal_retreat_before_turn=unknown;
 double extraction_before_raise=unknown,extraction_before_turn=unknown;
 ScoreProfile preload{},stack{};
 double collection_lift=unknown,safe_retreat_lift=unknown;
 unsigned stable_ms=200;
 bool preload_only=false; // independently qualified route; must end at first score
 bool field_pickup_qualified=false; // separately surveyed field/wall stack capture and retreat; never implied by route geometry
 bool separate_third_profile=false; // optional third score may use different measured goal/lift geometry
 ScoreProfile third{};
 bool skills=false,skills_qualified=false; // explicit 60s route; never implied by match approval
 const ScoreProfile* skills_profiles=nullptr;unsigned skills_score_count=0;
 const CycleBudget* skills_cycles=nullptr;unsigned skills_cycle_count=0; // starts immediately after each completed score
};
bool secondCycleAllowed(const Plan&,unsigned elapsed);
bool cycleFits(unsigned deadline,unsigned elapsed,const CycleBudget&);
const char* validate(const Plan&);
class Port : public auton::Port {
public:
 virtual bool stationary()=0;
 virtual bool openAt(Pose,double,double,double,double)=0;
 virtual bool loaderClear()=0; // explicit fresh condition; native default denies
 virtual bool checkpoint(const Stage&,const auton::Sample&)=0;
 virtual Range range(int)=0;
 virtual bool geometryValid(int,double)=0;
 virtual void stopMotion()=0;
 virtual void configureStage(const Stage&) {}
 // Observational only: no motion, no new authority. A null error means stage completion.
 virtual void stageResult(unsigned,const Stage&,unsigned,const char*) {}
 // Hardware adapter rechecks the clamp gate immediately before the write.
 virtual bool closeAt(Pose,double,double,double,double){return false;}
};
auton::Result execute(const Plan&,Port&);
Plan authoredPlan();
void runConfigured();
}
