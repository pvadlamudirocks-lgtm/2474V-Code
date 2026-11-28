#pragma once
#include <array>
#include <cstdint>
// Host-test fixture only. Matches the audited four drive ports; never used in the V5 build.
namespace robot_config::drive {
inline constexpr std::array<std::int8_t,2> left_ports{-6,4};
inline constexpr std::array<std::int8_t,2> right_ports{-3,2};
}
