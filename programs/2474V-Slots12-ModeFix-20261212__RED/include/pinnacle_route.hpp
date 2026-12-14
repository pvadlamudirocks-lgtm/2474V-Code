#pragma once
// V11 FLOW TEST: V8 coordinates, speed caps and lift targets preserved.
// Coordinate frame: inches, +X right, +Y forward, headings clockwise from +Y.
// Each row is an existing stage, not permission to add/reorder stages.
// Sequence and clearance/health checks remain in robot_runtime.cpp.
namespace pinnacle_route {
struct Point { float x, y; int timeout_ms, max_speed; float min_speed = 0, early_exit_in = 0; };
struct Turn { float heading; int timeout_ms, max_speed; int min_speed = 0; float early_exit_deg = 0; };

// 1. Close claw; lift home. Drive forward.
inline constexpr Point initial_drive{0.021f, 20.308f, 3500, 65};
// 2. Turn toward transit.
inline constexpr Turn initial_turn{298.38f, 2200, 55, 15, 3.0f};
// 3. Drive to the lift staging location.
inline constexpr Point transit{ -18.874f, 17.003f, 3500, 65, 25, 0.60f};
// 4. Align robot for lift clearance.
inline constexpr Turn raise_alignment{213.55f, 2200, 55};
// 5. Raise lift to 361.67 deg. Default: wait before goal alignment.
// Enable ONLY after physically verifying the full lift/turn sweep on a clear field.
// Even when enabled, final translation waits for settled lift clearance and alignment.
inline constexpr bool overlap_raise_and_goal_turn = false;
// 6. Align toward alliance goal.
inline constexpr Turn goal_alignment{253.21f, 1800, 55};
// 7. Final scoring approach. V8 already includes the 1.5-in setback.
inline constexpr Point goal{-26.130f, 15.432f, 2500, 40};
// 8. Lower to 0 deg; settle; open claw (runtime).
// Lift targets, final hold and final heading warning policy remain unchanged.
// These two chained stages are less precise than normal settling.
static_assert(initial_turn.min_speed >= 0 && initial_turn.min_speed <= initial_turn.max_speed);
static_assert(transit.min_speed >= 0 && transit.min_speed <= transit.max_speed);
static_assert(initial_turn.early_exit_deg >= 0 && initial_turn.early_exit_deg <= 3.0f);
static_assert(transit.early_exit_in >= 0 && transit.early_exit_in <= 0.60f);
}
