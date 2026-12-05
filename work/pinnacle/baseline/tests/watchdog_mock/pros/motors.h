#pragma once
#include <cstdint>
#include <climits>
namespace pros {enum {E_MOTOR_ENCODER_INVALID=INT_MAX,E_MOTOR_GEARSET_INVALID=INT_MAX};namespace c {inline int motor_reads=0;inline double motor_get_position(std::int8_t){++motor_reads;return 0;}inline int motor_get_encoder_units(std::int8_t){return 2;}inline int motor_get_gearing(std::int8_t){return 2;}}}
