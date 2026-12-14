#pragma once
#include "api.h"
#include <atomic>

namespace match_profile {

enum class Mode { waiting, competition, skills, locked };

inline std::atomic<Mode> selected{Mode::waiting};

inline bool driverAllowed() {
    if(pros::competition::is_disabled() ||
       pros::competition::is_autonomous())
        return false;

    const auto mode=selected.load();
    const bool connected=pros::competition::is_connected();

    return (mode==Mode::competition && connected) ||
           (mode==Mode::skills && !connected);
}

}