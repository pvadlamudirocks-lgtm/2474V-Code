#pragma once
#include "pinnacle_config.hpp"
#include "powered_test_menu.hpp"
namespace robot::quiet_match {
// Normal competition-switch practice: standard Brain display; no UI input required.
// Calibration and explicit legacy diagnostic-menu builds retain their tools.
inline constexpr bool enabled=VALKYRIE_AUTON_COMMAND_INTERFACE==2 &&
    !test_menu::enabled && pinnacle::config::calibration_mode==pinnacle::Mode::off;
}
