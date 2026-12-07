#pragma once
#include "pinnacle_config.hpp"
#include "override_authoring.hpp"

namespace robot::override_routes {
using namespace robot::pinnacle;
// Deliberately empty route slots. Add only independently surveyed waypoints,
// verified clearances, measured mechanism profiles and explicit cycle budgets.
// Static lifetime is required for Stage, Navigation path, Region and budget arrays.
inline constexpr std::array<Stage,0> auto1_stages{},auto2_stages{},skills_stages{};
inline constexpr Plan auto1_config{},auto2_config{};
inline constexpr Plan skills_config{.deadline=60000,.skills=true};
inline Plan selectedPlan(){
 Plan p{};
 switch(config::override_route){
 case config::OverrideRoute::auto1:p=auto1_config;p.stages=auto1_stages.data();p.count=auto1_stages.size();break;
 case config::OverrideRoute::auto2:p=auto2_config;p.stages=auto2_stages.data();p.count=auto2_stages.size();break;
 case config::OverrideRoute::skills:p=skills_config;p.stages=skills_stages.data();p.count=skills_stages.size();break;
 case config::OverrideRoute::legacy:break;
 }
 return p;
}
}
