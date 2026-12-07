#pragma once
#include <atomic>
#include <cstdint>
#include <cstring>
#include <cmath>
#include "auton_commands.hpp"

// Dedicated non-field build. Selection alone never acquires an actuator.
#ifndef VALKYRIE_POWERED_TEST_MENU
#define VALKYRIE_POWERED_TEST_MENU 0
#endif
static_assert(VALKYRIE_POWERED_TEST_MENU==0||VALKYRIE_POWERED_TEST_MENU==1);
namespace robot::test_menu {
inline constexpr bool enabled=VALKYRIE_POWERED_TEST_MENU==1;
struct Mode {bool connected=false,switch_connected=false,field=false,autonomous=false,disabled=true;};
constexpr bool maySelect(Mode m){return !m.field&&(m.disabled||!m.autonomous)&&(!m.connected||m.switch_connected);}
constexpr bool mayRun(Mode m){return m.connected&&m.switch_connected&&!m.field&&m.autonomous&&!m.disabled;}
enum class Test:unsigned {none,stationary,forward24,forward48,short6,reverse24,cw90,ccw90,turn180,turn15,wrap,diagonal,boomerang,reverse_boomerang,swing,chain,return_origin,offset_cw,offset_ccw,lift_timing,overlap,segment,count};
inline constexpr const char* names[]={"none","stationary","forward24","forward48","short6","reverse24","cw90","ccw90","turn180","turn15","wrap","diagonal","boomerang","reverse_boomerang","swing","chain","return_origin","offset_cw","offset_ccw","lift_timing","overlap","segment"};
static_assert(sizeof(names)/sizeof(names[0])==unsigned(Test::count));
constexpr const char* name(Test t){return unsigned(t)<unsigned(Test::count)?names[unsigned(t)]:"invalid";}
inline Test lookup(const char* s){for(unsigned i=1;i<unsigned(Test::count);++i)if(std::strcmp(s,names[i])==0)return Test(i);return Test::none;}
enum class Action{none,help,select,cancel,invalid};
struct Command {Action action=Action::none;Test test=Test::none;};
class Parser {
 char line_[48]{};unsigned size_=0;bool collecting_=false,overflow_=false;
public:
 bool collecting()const{return collecting_;}
 Command feed(char c,bool allowed){
  if(!allowed){size_=0;collecting_=overflow_=false;return {};}
  if(c==':'&&!collecting_){size_=0;collecting_=true;overflow_=false;return {};}
  if(!collecting_)return {};
  if(c!='\r'&&c!='\n'){if(size_+1<sizeof(line_))line_[size_++]=c;else overflow_=true;return {};}
  collecting_=false;line_[size_]=0;size_=0;
  if(overflow_||std::strncmp(line_,"test=",5)!=0)return {Action::invalid};
  const char* s=line_+5;
  if(std::strcmp(s,"menu")==0)return {Action::help};
  if(std::strcmp(s,"cancel")==0)return {Action::cancel};
  const auto test=lookup(s);return test==Test::none?Command{Action::invalid}:Command{Action::select,test};
 }
};
// One atomic word: one-shot selection and 24-bit seconds timestamp. A selection
// cannot be reused by a later autonomous period. Five minutes is not an execution timer.
class Selection {
 std::atomic<std::uint32_t> word_{0};
 static constexpr std::uint32_t mask=0xFFFFFFu;
 static constexpr unsigned ttl_seconds=300;
 static Test decode(std::uint32_t w,unsigned now){
  const unsigned id=w&255u,age=(((now/1000u)&mask)-(w>>8))&mask;
  return id>0&&id<unsigned(Test::count)&&age<=ttl_seconds?Test(id):Test::none;
 }
public:
 bool arm(Test t,unsigned now,Mode m){if(!maySelect(m)||t==Test::none||unsigned(t)>=unsigned(Test::count))return false;word_.store((((now/1000u)&mask)<<8)|unsigned(t));return true;}
 void clear(){word_.store(0);}
 Test pending(unsigned now){auto w=word_.load();const auto t=decode(w,now);if(w&&t==Test::none)word_.compare_exchange_strong(w,0);return t;}
 Test take(unsigned now,Mode m){const auto w=word_.exchange(0);return mayRun(m)?decode(w,now):Test::none;}
};
inline Selection selection;
// Explicit surveyed, unloaded single-segment diagnostic. No mechanism actions.
enum class SegmentKind {point,heading,pose};
struct SegmentTrial {
 bool configured=false,reference_qualified=false;
 SegmentKind kind=SegmentKind::pose;
 robot::auton::Pose start{NAN,NAN,NAN},target{NAN,NAN,NAN};
 unsigned timeout=0;
 float max_speed=NAN,lead=.6f,horizontal_drift=0;
 bool reverse=false;
};
inline bool validSegment(const SegmentTrial& s){
 const auto finite=[](robot::auton::Pose p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.heading);};
 if(!s.configured||!s.reference_qualified||!finite(s.start)||!finite(s.target)||!s.timeout||s.timeout>10000||!std::isfinite(s.max_speed)||s.max_speed<=0||s.max_speed>60)return false;
 const double length=std::hypot(s.target.x-s.start.x,s.target.y-s.start.y);
 if(s.kind==SegmentKind::heading)return length<=.001&&!s.reverse;
 if(s.kind!=SegmentKind::point&&s.kind!=SegmentKind::pose)return false;
 if(length<=.001)return false;
 return s.kind==SegmentKind::point||(std::isfinite(s.lead)&&s.lead>=0&&s.lead<=1&&std::isfinite(s.horizontal_drift)&&s.horizontal_drift>=0);
}
// Author only after a measured physical start and a reviewed clear unloaded path.
inline constexpr SegmentTrial segment_trial{};
}
