#pragma once
#include <cmath>
namespace robot::toggle_auto {
enum class Color{unknown,red,blue,other};
enum class State{idle,seeking,target_reached,manual_override,timeout,sensor_fault};
struct Config{bool qualified=false;int direction=0;unsigned confirmation=0,rearm=0,timeout=0,invalid_limit=0,sample_ms=0;};
struct Reading{Color color=Color::unknown;bool valid=false;unsigned timestamp=0;};
class Controller{
 State state_=State::idle;unsigned started_=0,candidate_=0,last_=0,invalid_=0;Color previous_=Color::unknown;bool tracking_=false,seen_=false;
public:
 State state()const{return state_;}
 void cancel(){state_=State::idle;tracking_=seen_=false;previous_=Color::unknown;}
 int update(const Config& c,Color target,Reading r,unsigned now,bool authorized_driver,bool autonomous,bool manual){
  // Autonomous is an unconditional veto, independent of qualification/color.
  if(autonomous||!authorized_driver){cancel();return 0;}
  if(manual){state_=State::manual_override;tracking_=false;return 0;}
  if(!c.qualified||target==Color::unknown||(c.direction!=1&&c.direction!=-1)||!c.confirmation||!c.rearm||!c.timeout||!c.invalid_limit||!c.sample_ms)return 0;
  if(state_==State::manual_override){state_=State::idle;tracking_=false;seen_=false;}
  if(state_==State::seeking&&now-started_>=c.timeout){state_=State::timeout;return 0;}
  if(seen_&&now-last_<c.sample_ms)return state_==State::seeking?127*c.direction:0;
  seen_=true;last_=now;
  if(!r.valid||now-r.timestamp>c.sample_ms*2||r.color==Color::unknown){
   tracking_=false;if(state_==State::seeking){if(!invalid_)invalid_=now;if(now-invalid_>=c.invalid_limit){state_=State::sensor_fault;return 0;}}return state_==State::seeking?127*c.direction:0;
  }
  invalid_=0;
  if(!tracking_||previous_!=r.color){candidate_=now;previous_=r.color;tracking_=true;}
  if(state_==State::seeking&&now-started_>=c.timeout){state_=State::timeout;return 0;}
  if(r.color==target&&now-candidate_>=c.confirmation){state_=State::target_reached;return 0;}
  // Fault/timeout recovery requires a confirmed target first. Manual release re-arms.
  if(state_==State::manual_override||state_==State::sensor_fault||state_==State::timeout)return 0;
  if(r.color!=target&&now-candidate_>=c.rearm&&state_!=State::seeking){state_=State::seeking;started_=now;}
  return state_==State::seeking?127*c.direction:0;
 }
};
}
