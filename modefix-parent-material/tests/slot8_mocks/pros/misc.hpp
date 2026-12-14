#pragma once
#include "competition_session.hpp"
#include <functional>
namespace sim {
inline robot::competition::Mode mode{};
inline unsigned clock=0;
inline std::function<void(unsigned)> step;
struct Stop {};
inline unsigned stop_at=1000;
}
namespace pros {
inline unsigned millis(){return sim::clock;}
inline void delay(unsigned ms){sim::clock+=ms;if(sim::step)sim::step(sim::clock);if(sim::clock>=sim::stop_at)throw sim::Stop{};}
namespace competition {
inline bool is_connected(){return sim::mode.connected;}
inline bool is_competition_switch(){return sim::mode.physical_switch;}
inline bool is_field_control(){return sim::mode.field;}
inline bool is_autonomous(){return sim::mode.autonomous;}
inline bool is_disabled(){return sim::mode.disabled;}
inline unsigned get_status(){return unsigned(sim::mode.disabled)|(unsigned(sim::mode.autonomous)<<1)|(unsigned(sim::mode.connected)<<2)|(unsigned(sim::mode.field)<<3);}
}
}
