#pragma once
#include <cstdint>
namespace pros::c {enum v5_device_e_t {E_DEVICE_NONE=0,E_DEVICE_MOTOR=2,E_DEVICE_ROTATION=4};inline int missing=0;
inline v5_device_e_t get_plugged_type(std::uint8_t p){return p==missing?E_DEVICE_NONE:p==16?E_DEVICE_ROTATION:E_DEVICE_MOTOR;}}
