#pragma once
#include "auton_commands.hpp"
namespace robot::auton {
struct RecordedPreload {
    Pose clear, goal, retreat;
    double clearance, score;
    unsigned toggle_ms;
    int clear_speed, turn_speed, approach_speed, reverse_speed;
};
// Skills-only extension. Coordinates are in the original start frame.
struct RecordedStack {
    Pose open, grab, retreat, align_forward, align_reverse, staging, goal, release;
    double pickup, recorded_pickup, carry, score;
    int approach_speed, reverse_speed, turn_speed;
};
// Alternate skills route: single pickup and second Alliance Goal release.
struct RecordedSecondScore {
    Pose open, grab, return_stage, turn_pose, goal, release;
    double open_height, recorded_open_height, grab_height, recorded_grab_height, clearance, score;
    int approach_speed, turn_speed;
};
void runRecordedPreload(const RecordedPreload& route, const RecordedStack* stack = nullptr,
                        const RecordedSecondScore* single = nullptr);
}
