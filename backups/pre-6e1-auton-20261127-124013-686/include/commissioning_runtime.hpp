#pragma once
namespace robot::commissioning {
// Only initialize() may start this persistent task. No other competition
// callback owns hardware or writes to motors. No native chassis/worker exists.
void start_runtime();
}
