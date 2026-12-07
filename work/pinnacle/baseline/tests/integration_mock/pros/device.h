#pragma once
#include <cstdint>
namespace pros::c {
enum v5_device_e_t {E_DEVICE_NONE=0,E_DEVICE_MOTOR=2,E_DEVICE_ROTATION=4,E_DEVICE_IMU=6};
inline int missing=0,port_reads=0;
inline v5_device_e_t get_plugged_type(std::uint8_t p){++port_reads;return p==missing?E_DEVICE_NONE:p==20?E_DEVICE_IMU:(p==5||p==7||p==16)?E_DEVICE_ROTATION:E_DEVICE_MOTOR;}
}
