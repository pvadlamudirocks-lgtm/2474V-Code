#pragma once
#include "simple_auton.hpp"
namespace offline_school {
using robot::auton::Pose;
constexpr bool enabled=true;
constexpr unsigned stage=1;
constexpr unsigned budget_ms=60000;
// School V3.8 surveyed anchors; intermediate retreat/staging are provisional.
constexpr Pose exitStart{0.000f,4.500f,0.000f};
constexpr Pose preload{15.376f,13.311f,91.500f};
constexpr Pose staging{10.378f,13.442f,91.500f};
constexpr Pose retreatPreload{-0.185f,12.475f,86.920f};
constexpr Pose pickup1{19.821f,29.475f,42.090f};
constexpr Pose score1{23.382f,20.915f,157.230f};
constexpr Pose retreat1{21.253f,25.986f,157.230f};
constexpr Pose pickup2{41.245f,16.341f,121.230f};
constexpr Pose score2{32.828f,14.137f,254.780f};
constexpr Pose finish{36.691f,15.174f,254.690f};
constexpr double preload_clearance=139.740;
constexpr double preload_score=0.000;
constexpr double pickup1_height=0.000;
constexpr double stack1_clearance=281.070;
constexpr double stack1_score=0.000;
constexpr double pickup2_height=0.000;
constexpr double stack2_clearance=503.430;
constexpr double stack2_score=0.000;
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
