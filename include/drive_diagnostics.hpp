#pragma once
namespace drive_diagnostics {
// Temporary diagnostic switches; neither changes a control calculation.
inline constexpr bool enabled = true;
inline constexpr bool quiet_periodic = true;
inline constexpr unsigned sample_ms = 200, slow_ms = 1000;
// Explicitly tracked configuration, not a live geometry getter. Verified against main.cpp.
inline constexpr double configured_wheel_diameter_in = 2.75;
void begin();
void end();
bool suppress_periodic();
void input(int raw_left_y,int raw_right_x,int forward,int turn,int mixed_left,int mixed_right,bool coast);
void loop_complete(unsigned started_ms);
void background_update(); // Existing display task only, outside the screen mutex.
}
