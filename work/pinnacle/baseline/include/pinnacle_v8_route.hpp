#pragma once

// A route definition, not a motor controller. Edit the values in src/autons.cpp.
// Coordinates are inches; heading and lift position are degrees; speed is 1..127.
namespace robot {
struct PinnaclePoint {
    float x, y;
    int timeout_ms;
    float max_speed;
};
struct PinnacleTurn {
    float heading;
    int timeout_ms;
    int max_speed;
};
struct PinnacleRoute {
    PinnaclePoint clearance_drive;
    PinnacleTurn initial_turn;
    PinnaclePoint transit_drive;
    PinnacleTurn lift_alignment;
    double lift_clearance_deg;
    PinnacleTurn goal_alignment;
    PinnaclePoint scoring_drive;
    // V8 always lowers to home (0 deg), settles, then opens the claw.
    // The order and safety checkpoints are fixed by the V8 runner.
};
}
