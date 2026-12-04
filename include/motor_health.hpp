#pragma once
#include "drive_diagnostics.hpp"
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
namespace robot::motor_health {
inline constexpr std::array<int,8> ports{6,4,3,2,13,14,15,19};
inline constexpr const char* roles[]{"L","L","R","R","LIFT","LIFT","LIFT","TOGGLE"};
enum class State:unsigned{unknown,available,telemetry,disconnected,electrical,overheat,overcurrent,no_motion,repair_latched};
inline const char* state_name(State s){constexpr const char* n[]{"UNKNOWN","READY","API ERROR","NO DEVICE","ELECTRICAL","HOT","CURRENT","NOT MOVING","REPAIR LATCH"};return n[unsigned(s)];}
// T=over-temperature, HB=H-bridge driver fault, OC=current limit, BOC=bridge OC.
inline const char* fault_name(unsigned f){constexpr const char* n[]{"NONE","T","HB","T+HB","OC","T+OC","HB+OC","T+HB+OC","BOC","T+BOC","HB+BOC","T+HB+BOC","OC+BOC","T+OC+BOC","HB+OC+BOC","T+HB+OC+BOC","?","?+T","?+HB","?+T+HB","?+OC","?+T+OC","?+HB+OC","?+T+HB+OC","?+BOC","?+T+BOC","?+HB+BOC","?+T+HB+BOC","?+OC+BOC","?+T+OC+BOC","?+HB+OC+BOC","?+T+HB+OC+BOC"};return n[(f&15u)+(f&~15u?16:0)];}
inline const char* flag_name(unsigned f){constexpr const char* n[]{"NONE","BUSY","ZVEL","BUSY+ZVEL","ZPOS","BUSY+ZPOS","ZVEL+ZPOS","BUSY+ZVEL+ZPOS","?","?+BUSY","?+ZVEL","?+BUSY+ZVEL","?+ZPOS","?+BUSY+ZPOS","?+ZVEL+ZPOS","?+BUSY+ZVEL+ZPOS"};return n[(f&7u)+(f&~7u?8:0)];}
struct Sample{unsigned port=0,ms=0,faults=0,flags=0,errors=0,device=0;int request=0;unsigned request_kind=0,request_ms=0,request_ok=0;double rpm=NAN,current=NAN,temperature=NAN,voltage=NAN,position=NAN;int units=-1,gear=-1;std::array<int,10> api_errno{};};
static_assert(sizeof(Sample)%4==0);
struct Decision{State state=State::unknown;bool power_available=false,electrical=false,response_observed=false;};
inline Decision classify(const Sample& s,double temp_limit=65){
 if(!s.device)return {s.errors&128u?State::telemetry:State::disconnected};
 // A valid dangerous fault is not overridden by successful RPM or another API failure.
 if(!(s.errors&1u)&&((s.faults&10u)||(s.faults&~15u)))return {State::electrical,false,true};
 if(!(s.errors&1u)&&(s.faults&1u)&&(!std::isfinite(s.temperature)||s.temperature<50||s.temperature>=temp_limit))return {State::overheat};
 if(s.errors||!std::isfinite(s.temperature)||!std::isfinite(s.current)||!std::isfinite(s.rpm)||!std::isfinite(s.voltage)||!std::isfinite(s.position))return {State::telemetry};
 if(s.temperature<0||s.temperature>=temp_limit)return {State::overheat};
 if(s.current<0||s.current>2500)return {State::overcurrent};
 const bool response=s.request_ok&&s.request&&s.voltage!=0&&s.rpm!=0;
 // Zero speed under command is evidence, not proof of failure (load/hold/contact unknown).
 return {s.faults&1u?State::overheat:s.faults&4u?State::overcurrent:s.request_ok&&s.request&&s.rpm==0?State::no_motion:State::available,true,false,response};
}
inline int index(int port){for(unsigned i=0;i<ports.size();++i)if(ports[i]==std::abs(port))return int(i);return -1;}
inline std::array<diagnostics::Mailbox<Sample>,8> samples;
struct Request{int value=0;unsigned kind=0,ms=0,ok=0;};
inline std::array<diagnostics::Mailbox<Request>,8> requests;
inline std::array<std::atomic<bool>,8> electrical_latch{};
inline std::array<std::atomic<unsigned>,8> read_errors{},electrical_reports{},latched_fault_mask{};
inline void command(int port,int value,unsigned kind,unsigned ms,bool ok){const int i=index(port);if(i>=0)requests[i].publish({value,kind,ms,unsigned(ok)});}
inline bool latched(int port){const int i=index(port);return i>=0&&electrical_latch[i].load();}
inline void danger(int port,unsigned faults,bool valid){const int i=index(port);if(i>=0&&valid&&((faults&10u)||(faults&~15u))){latched_fault_mask[i].fetch_or(faults);electrical_latch[i]=true;++electrical_reports[i];}}
inline bool read(unsigned i,Sample& s){return i<samples.size()&&samples[i].read(s);}
inline void publish(unsigned i,Sample s){if(i>=samples.size())return;Request r;if(requests[i].read(r)){s.request=r.value;s.request_kind=r.kind;s.request_ms=r.ms;s.request_ok=r.ok;}danger(s.port,s.faults,!(s.errors&1));if(s.errors)++read_errors[i];samples[i].publish(s);}
// Architecture gate only: current four-motor writer is never silently rewired.
struct Authority{std::array<bool,4> healthy{};bool isolated=false,drag_verified=false,balanced_verified=false,limits_qualified=false,localization=false,clearance=false,manual_qualified=false,autonomous_qualified=false;};
inline const char* reduced_drive_rejection(const Authority& a,bool autonomous){unsigned l=unsigned(a.healthy[0])+a.healthy[1],r=unsigned(a.healthy[2])+a.healthy[3];if(!l||!r)return "no bilateral authority";if(l!=r)return "asymmetric authority";if(!a.isolated)return "failed motor isolation unverified";if(!a.drag_verified||!a.balanced_verified||!a.limits_qualified)return "drag/balance/limits unqualified";if(autonomous&&(!a.localization||!a.clearance))return "localization/clearance absent";if(autonomous?!a.autonomous_qualified:!a.manual_qualified)return "physical qualification absent";return nullptr;}
inline constexpr bool reduced_drive_implementation_qualified=false;
inline bool drive_latched(){for(unsigned i=0;i<4;++i)if(electrical_latch[i].load())return true;return false;}
struct ReadBudget{unsigned count=0,last=0;bool take(unsigned now){if(count&&now-last>=1000u)count=0;if(count>=3)return false;++count;last=now;return true;}};
// Optional diagnostic sampling. One configured port per observer pass, no motor output.
void sample_next(unsigned now);
}