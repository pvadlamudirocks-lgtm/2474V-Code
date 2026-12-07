#pragma once
#include "native_motion.hpp"
#include <cstdint>
#include <cstdlib>

// Separate builds. Default is the accepted normal driver, never a test.
#ifndef VALKYRIE_6C_BENCH
#define VALKYRIE_6C_BENCH 0
#endif
#ifndef VALKYRIE_6C_NATIVE
#define VALKYRIE_6C_NATIVE 0
#endif
#ifndef VALKYRIE_6D_SHADOW
#define VALKYRIE_6D_SHADOW 0
#endif
#ifndef VALKYRIE_6C_TEST
#define VALKYRIE_6C_TEST 1
#endif
#ifndef VALKYRIE_6E1_POWERED
#define VALKYRIE_6E1_POWERED 0
#endif
#ifndef VALKYRIE_6E1_P23_BASELINE
#define VALKYRIE_6E1_P23_BASELINE 0
#endif
namespace robot::commissioning::phase6c {
static_assert(VALKYRIE_6E1_P23_BASELINE==0 || VALKYRIE_6E1_P23_BASELINE==1);
static_assert(!VALKYRIE_6E1_P23_BASELINE || VALKYRIE_6E1_POWERED,
              "P2/P3 baseline acknowledgement is limited to the powered 24-inch test");
inline constexpr bool p23_baseline=VALKYRIE_6E1_P23_BASELINE;
static_assert(VALKYRIE_6C_BENCH==0 || VALKYRIE_6C_BENCH==1);
static_assert(VALKYRIE_6C_NATIVE==0 || VALKYRIE_6C_NATIVE==1);
static_assert(!(VALKYRIE_6C_BENCH && VALKYRIE_6C_NATIVE));
// Reviewed only for Phase 6E.1: synchronous point preset 1 with strict live
// health, competition autonomous authorization, task identity, bounded output and confirmed stop/unbind.
// This is software approval, NOT clearance of the P2/P3 physical fault blocker.
// Existing guarded output review; autonomous entry adaptation still needs physical qualification.
inline constexpr bool native_review_approved=true;
inline constexpr bool powered=VALKYRIE_6E1_POWERED;
static_assert(VALKYRIE_6E1_POWERED==0 || VALKYRIE_6E1_POWERED==1);
static_assert(!VALKYRIE_6C_NATIVE,"Legacy autonomous-only powered path remains locked; use Phase 6E.1");
static_assert(!powered || (native_review_approved && !VALKYRIE_6C_BENCH && !VALKYRIE_6D_SHADOW && VALKYRIE_6C_TEST==1),
              "Phase 6E.1 permits only point preset 1, never bench/shadow/other native presets");
static_assert(VALKYRIE_6D_SHADOW==0 || VALKYRIE_6D_SHADOW==1);
static_assert(!VALKYRIE_6D_SHADOW || (!VALKYRIE_6C_BENCH && !VALKYRIE_6C_NATIVE && VALKYRIE_6C_TEST==1));
inline constexpr bool shadow=VALKYRIE_6D_SHADOW;
inline constexpr bool bench=VALKYRIE_6C_BENCH;
inline constexpr bool native=VALKYRIE_6C_NATIVE;
inline constexpr int test=VALKYRIE_6C_TEST;
static_assert(test>=1 && test<=6);
inline constexpr int bench_mv=2000;
inline constexpr std::uint32_t bench_ms=1500;
// One pulse on a fresh held R2 edge, after observing a neutral release. No
// repeat while held; releasing R2, A, lost input or unsafe conditions stop.
class BenchPulse {
public:
    int step(bool safe,bool held,std::uint32_t now){
        if(!safe){reset();return 0;}
        if(!held){armed_=true;running_=false;return 0;}
        if(!running_&&armed_){armed_=false;running_=true;start_=now;}
        if(!running_)return 0;
        if(now-start_>=bench_ms){running_=false;return 0;}
        return bench_mv;
    }
    void reset(){armed_=running_=false;}
private:bool armed_=false,running_=false;std::uint32_t start_=0;
};
// Initial PD seeds, NOT tuned or production values. Units follow LemLib 0.5.6.
struct Gains {float p,i,d,windup,small,small_ms,large,large_ms,slew;};
inline constexpr Gains lateral{4,0,12,0,.5F,150,1,300,0};
inline constexpr Gains angular{1.5F,0,8,0,1.5F,150,3,300,0};
inline constexpr float drift=2; // provisional; verify drivetrain before pose runs
inline navigation::Command preset(int id){
    navigation::Command c{}; c.max_speed=30;c.timeout_ms=4000;c.min_speed=0;c.early_exit=0;
    switch(id){
    case 1:c.kind=navigation::Kind::point;c.y=24;break;
    case 2:c.kind=navigation::Kind::turn;c.heading=90;c.max_speed=25;break;
    case 3:c.kind=navigation::Kind::turn;c.heading=-90;c.max_speed=25;break;
    case 4:c.kind=navigation::Kind::point;c.y=-24;c.forwards=false;break;
    case 5:c.kind=navigation::Kind::point;c.y=48;c.timeout_ms=5000;break;
    case 6:c.kind=navigation::Kind::pose;c.x=12;c.y=24;c.heading=45;c.lead=.4F;c.horizontal_drift=drift;c.timeout_ms=5000;break;
    default:c.max_speed=0;break;
    }
    return c;
}
}
