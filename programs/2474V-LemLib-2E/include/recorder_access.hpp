#pragma once
namespace robot::recording {
// Evidence permission only, including standalone disabled mode. Never motor authority.
constexpr bool passive_allowed(bool calibration_only,bool field_connected,bool autonomous,
                               bool no_motor_owner,bool odom_ready){
 return calibration_only&&!field_connected&&!autonomous&&no_motor_owner&&odom_ready;
}
}
