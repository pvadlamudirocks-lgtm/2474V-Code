#pragma once
#include "automatic_toggle.hpp"
namespace robot::toggle_auto {
// Autonomous-only decision logic. No hardware writes, threads or route calls.
enum class AutoState { idle, seeking, confirming, reached, timeout, fault };
struct AutoStep { int command; AutoState state; bool departure_ready; };
class AutoController {
 AutoState state_=AutoState::idle;
 unsigned start_=0, seek_start_=0, target_at_=0, absent_at_=0, last_sample_=0;
 bool seen_=false, absent_=false, latched_=false, active_=false;
 int command_=0;
 AutoStep result(unsigned now) const {
  return {command_, state_, state_==AutoState::reached||state_==AutoState::timeout||state_==AutoState::fault||
    (state_==AutoState::idle && now-start_>=150u)};
 }
public:
 void reset(unsigned now){*this=AutoController{};start_=now;}
 AutoStep update(const Config& c,Color target,Reading r,unsigned now){
  if(!c.qualified||target==Color::unknown||c.direction!=1||!c.timeout||!c.confirmation||!c.rearm||!c.sample_ms){state_=AutoState::fault;command_=0;latched_=true;return result(now);}
  if(active_&&now-seek_start_>=c.timeout){state_=AutoState::timeout;command_=0;active_=false;latched_=true;return result(now);}
  if(!r.valid||now-r.timestamp>2*c.sample_ms){state_=AutoState::fault;command_=0;active_=false;latched_=true;absent_=false;return result(now);}
  if(seen_&&r.timestamp==last_sample_)return result(now);
  seen_=true;last_sample_=r.timestamp;
  if(r.color==Color::unknown){
   command_=0;
   if(!absent_){absent_=true;absent_at_=r.timestamp;}
   if(r.timestamp-absent_at_>=c.rearm){latched_=false;active_=false;state_=AutoState::idle;}
   else if(!latched_)state_=active_?AutoState::seeking:AutoState::idle;
   return result(now);
  }
  absent_=false;
  if(latched_)return result(now);
  if(r.color==target){
   command_=0; // stop on first target sample, not after confirmation
   if(state_!=AutoState::confirming){state_=AutoState::confirming;target_at_=r.timestamp;}
   if(r.timestamp-target_at_>=c.confirmation){state_=AutoState::reached;active_=false;latched_=true;}
   return result(now);
  }
  if(!active_){active_=true;seek_start_=now;}
  state_=AutoState::seeking;command_=127*c.direction;
  return result(now);
 }
};
}
