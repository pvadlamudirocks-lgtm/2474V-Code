#pragma once
#include <cstdint>
namespace pros::c {inline int rotation_reads=0;inline int rotation_get_position(std::uint8_t p){++rotation_reads;return 100*p;}}
