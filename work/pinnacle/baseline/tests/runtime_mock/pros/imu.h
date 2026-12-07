#pragma once
#include <cstdint>
namespace pros::c {inline int imu_reads=0;inline double imu_get_rotation(std::uint8_t){++imu_reads;return 17.5;}}
