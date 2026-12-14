#pragma once
#include "auton_commands.hpp"
#include <cstddef>
#include <limits>
namespace robot::pinnacle {
constexpr double unset=std::numeric_limits<double>::quiet_NaN();
// Regions describe qualified swept-volume clearance, not just a waypoint.
struct Region {
 bool qualified=false;
 double min_x=unset,max_x=unset,min_y=unset,max_y=unset;
 double heading=unset,heading_tolerance=unset;
};
bool validRegion(const Region&);
bool inside(const Region&,auton::Pose);
struct PathProgress {bool valid=false;double distance=0,fraction=0,cross_track=0;};
PathProgress pathProgress(const auton::Pose* path,std::size_t count,auton::Pose current,double width);
enum class LiftTravel {hold,raise,lower};
enum class FrontProfile {none,collection,preload_score,stack_score};
enum class NativeAuthorization {diagnostic,field};
struct ModeState {bool connected=false,competition_switch=false,field=false,autonomous=false,disabled=true;};
bool authorizedMode(NativeAuthorization,bool diagnostic_approved,bool field_approved,ModeState);
struct Navigation {
 bool qualified=false;
 auton::MoveToPoseParams motion{};
 const auton::Pose* path=nullptr;std::size_t path_count=0;
 double path_width=unset,entry_tolerance=unset;
 const Region* regions=nullptr;std::size_t region_count=0;
 LiftTravel lift=LiftTravel::hold;
 double lift_target=unset,entry_lift=unset,trigger_progress=unset;
 const Region* lift_regions=nullptr;std::size_t lift_region_count=0;
 bool chain=false;
 unsigned lift_timeout_ms=0; // independent of individual motion segments
};
struct Stage;struct Plan;class Port;
const char* validateNavigation(const Stage&);
bool chainCompatible(const Stage&,const Stage&,double xy,double heading);
bool clearanceNow(auton::Pose reference,auton::Pose current,double distance,double lateral,const Region& alternative);
struct NavigationState {bool incoming_chain=false,lift_running=false; unsigned lift_started=0,lift_budget=0;};
const char* navigate(const Stage&,const Plan&,Port&,unsigned begun,NavigationState&,
                    bool after_score,auton::Pose score,bool after_loader,auton::Pose loader);
}
