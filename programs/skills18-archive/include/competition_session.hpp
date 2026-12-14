#pragma once
#include <cstdint>

// Slot 8 Batch 1: authorization/timing only. No motion or lift tuning here.
namespace robot::competition {
struct Mode { bool connected=false, physical_switch=false, field=false, autonomous=false, disabled=true; };
enum class Profile : unsigned { match_preload=0, development_one_stack=1, skills_neutral=2 };
#ifndef VALKYRIE_COMPETITION_PROFILE
#define VALKYRIE_COMPETITION_PROFILE 0
#endif
static_assert(VALKYRIE_COMPETITION_PROFILE>=0&&VALKYRIE_COMPETITION_PROFILE<=2,
              "0=15s preload match fallback; 1=60s non-field development; 2=60s Skills");
inline constexpr Profile selected=static_cast<Profile>(VALKYRIE_COMPETITION_PROFILE);
inline constexpr unsigned cancellation_reserve_ms=350;
constexpr unsigned duration(Profile p){return p==Profile::match_preload?15000u:60000u;}
constexpr unsigned routeStage(Profile p){return p==Profile::match_preload?7u:3u;}
constexpr const char* name(Profile p){return p==Profile::match_preload?"MATCH_PRELOAD_15S":p==Profile::skills_neutral?"SKILLS18_60S":"DEV_STACK1_60S";}
constexpr bool enabledAutonomous(Mode m){return m.autonomous&&!m.disabled;}
// Exact PROS4.2.1 mask interpretation. SYSTEM/CONNECTED identify the SDK's
// field/switch classification; they are NOT prerequisites for Timed Run.
constexpr Mode decodeStatus(unsigned s){
    const bool connected=(s&4u)!=0;
    return {connected,connected&&(s&8u)==0,connected&&(s&8u)!=0,(s&2u)!=0,(s&1u)!=0};
}
constexpr bool authorized(Profile p,Mode m){
    if(!enabledAutonomous(m))return false;
    if(p==Profile::match_preload||p==Profile::skills_neutral)return true; // Timed Run, switch or official field
    return p==Profile::development_one_stack&&!m.field; // never60s on official field
}
struct Window {
    unsigned started=0, limit=15000;
    constexpr unsigned elapsed(unsigned now)const{return now-started;}
    constexpr bool outputAllowed(unsigned now)const{
        return limit>cancellation_reserve_ms&&elapsed(now)<limit-cancellation_reserve_ms;
    }
};
// Only a genuine disabled/driver boundary can rearm an enabled autonomous period.
// Repeated callbacks within one enabled period cannot cause a second execution.
class PeriodLatch {
    unsigned boundary_=0;
    bool serviced_=false;
public:
    bool serviced()const{return serviced_;}
    void observe(bool enabled_auton,unsigned boundary){
        if(!enabled_auton||boundary!=boundary_)serviced_=false;
        boundary_=boundary;
    }
    bool enter(bool enabled_auton,unsigned boundary){
        observe(enabled_auton,boundary);
        if(!enabled_auton||serviced_)return false;
        serviced_=true;return true;
    }
};
Mode readMode();
void observeMode(Mode mode,unsigned now);
unsigned periodBoundary();
bool begin(Profile profile,unsigned now);
void end();
bool active();
bool allowed(unsigned now);
unsigned started();
unsigned limit();
}
