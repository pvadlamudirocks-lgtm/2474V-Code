#pragma once
#include <cstdint>
namespace pros::c {inline int imu_reads=0;inline double imu_get_rotation(std::uint8_t){++imu_reads;return 17.5;}}
namespace pros {enum imu_status_e_t{E_IMU_STATUS_READY=0,E_IMU_STATUS_CALIBRATING=1,E_IMU_STATUS_ERROR=255};namespace c {inline imu_status_e_t status=E_IMU_STATUS_READY;inline imu_status_e_t imu_get_status(std::uint8_t){return status;}}}

namespace pros::c {inline int imu_reset(std::uint8_t){return 1;}inline int imu_tare_rotation(std::uint8_t){return 1;}}
