#pragma once
namespace telemetry {
template<class... A>int printf(const char*,A...){return 0;}
inline void begin_auton_capture(){}inline void end_auton_capture(){}
}
