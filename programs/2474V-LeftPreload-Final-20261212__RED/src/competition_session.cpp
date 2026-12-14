#include "competition_session.hpp"
#include "pros/misc.hpp"
#include <atomic>
#include <limits>

namespace robot::competition {
namespace {
constexpr unsigned unset=std::numeric_limits<unsigned>::max();
std::atomic<unsigned> observed_start{unset}, boundary{0};
std::atomic<unsigned> session_start{0}, session_limit{0};
std::atomic<Profile> session_profile{Profile::match_preload};
std::atomic<bool> session_active{false};
}
Mode readMode(){return decodeStatus(pros::competition::get_status());}
void observeMode(Mode mode,unsigned now){
    if(enabledAutonomous(mode)){
        unsigned expected=unset;observed_start.compare_exchange_strong(expected,now);
    }else{
        // Publish a real end boundary before the timestamp is reusable. This also
        // retains a disabled callback occurring while the persistent service drains.
        boundary.fetch_add(1);
        observed_start=unset;
    }
}
unsigned periodBoundary(){return boundary.load();}
bool begin(Profile profile,unsigned now){
    const unsigned origin=observed_start.load();
    if(session_active.load()||origin==unset||!authorized(profile,readMode())||
       !Window{origin,duration(profile)}.outputAllowed(now))return false;
    session_start=origin;session_limit=duration(profile);session_profile=profile;
    session_active=true;
    if(!allowed(now)){session_active=false;return false;}
    return true;
}
void end(){session_active=false;}
bool active(){return session_active.load();}
bool allowed(unsigned now){return session_active.load()&&authorized(session_profile.load(),readMode())&&
    Window{session_start.load(),session_limit.load()}.outputAllowed(now);}
unsigned started(){return session_start.load();}
unsigned limit(){return session_limit.load();}
}
