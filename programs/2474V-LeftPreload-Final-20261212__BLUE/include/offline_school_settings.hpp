#pragma once
#include "simple_auton.hpp"
namespace offline_school {
using robot::auton::Pose;
constexpr bool enabled=true;
constexpr unsigned stage=3;
constexpr unsigned budget_ms=60000;
// School V3.8 surveyed anchors; intermediate retreat/staging are provisional.
constexpr Pose exitStart{0.000f,4.500f,0.000f};
constexpr Pose preload{-13.747f,15.801f,271.500f};
constexpr Pose staging{-7.671f,15.701f,271.500f};
constexpr Pose retreatPreload{-8.249f,15.657f,271.500f};
constexpr Pose pickup1{-18.300f,30.450f,329.280f};
constexpr Pose score1{-19.783f,22.385f,197.040f};
constexpr Pose retreat1{-19.027f,25.554f,198.310f};
constexpr Pose pickup2{-38.752f,17.331f,232.790f};
constexpr Pose score2{-31.224f,14.421f,106.240f};
constexpr Pose finish{-36.505f,15.959f,106.240f};
constexpr double preload_clearance=119.790;
constexpr double preload_score=38.410;
constexpr double pickup1_height=0.000;
constexpr double stack1_clearance=288.720;
constexpr double stack1_score=89.120;
constexpr double pickup2_height=0.000;
constexpr double stack2_clearance=403.950;
constexpr double stack2_score=305.160;
constexpr float pickup_speed=65.000f;
constexpr float retreat_speed=80.000f;
constexpr int turn_speed=65;
static_assert(stage>=1&&stage<=8);
static_assert(budget_ms==15000||budget_ms==60000);
static_assert(preload_score>=0&&preload_score<=400&&stack1_score>=0&&stack1_score<=400&&stack2_score>=0&&stack2_score<=400);
static_assert(preload_clearance>=preload_score&&preload_clearance<=510&&stack1_clearance>=stack1_score&&stack1_clearance<=510&&stack2_clearance>=stack2_score&&stack2_clearance<=510);
static_assert(pickup1_height>=0&&pickup1_height<=400&&pickup2_height>=0&&pickup2_height<=400);
static_assert(pickup_speed>=25&&pickup_speed<=80&&retreat_speed>=25&&retreat_speed<=80&&turn_speed>=25&&turn_speed<=70);
}
