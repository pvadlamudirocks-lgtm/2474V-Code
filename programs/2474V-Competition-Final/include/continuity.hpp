#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <cmath>
namespace robot::continuity {
enum class Code:unsigned {none,lock_output,lock_mechanism,lock_transition,heartbeat,drive_write,brake_write,zero_unconfirmed,mechanism_quarantine,localization,encoder,controller,mode,safety,task_optional,task_required,first_score,second_cycle_abandoned,task_display,task_recorder,task_keyboard,task_serial,task_monitor,task_competition,drive_read,drive_electrical,drive_temperature,drive_current,mechanism_health,count};
enum class Effect:unsigned {local,degraded,global,milestone};
inline constexpr const char* names[]{"none","lock.output","lock.mechanism","lock.transition","driver.heartbeat","drive.write","drive.brake","zero.unconfirmed","mechanism.quarantine","localization","encoder.feedback","controller","competition.mode","safety.stop","task.optional","task.required","score.completed","cycle.abandoned","task.display","task.recorder","task.keyboard","task.serial","task.monitor","task.competition","drive.read","drive.electrical","drive.temperature","drive.current","mechanism.health"};
struct Snapshot{Code code=Code::none;Effect effect=Effect::local;unsigned first=0,last=0,count=0,duration=0,recoveries=0,accepted=0;bool active=false;unsigned detail=0;};
class Ledger {
 struct Entry{std::atomic<unsigned> first{0},last{0},count{0},ended{0},recoveries{0},accepted{0},effect{0},detail{0};std::atomic<bool> active{false};};
 std::array<Entry,static_cast<unsigned>(Code::count)> entries_{};std::atomic<unsigned> latest_{0},total_{0};
public:
 void note(Code code,unsigned now,Effect effect,unsigned detail=0){if(code==Code::none||code>=Code::count)return;auto& e=entries_[unsigned(code)];if(e.count.fetch_add(1)==0)e.first=now;e.last=now;e.effect=unsigned(effect);e.detail=detail;e.active=effect!=Effect::milestone;if(effect==Effect::milestone)e.ended=now;++total_;latest_=unsigned(code);}
 void resolve(Code code,unsigned now){if(code==Code::none||code>=Code::count)return;auto& e=entries_[unsigned(code)];e.ended=now;e.active=false;}
 void recovery(Code code,bool accepted){if(code==Code::none||code>=Code::count)return;auto& e=entries_[unsigned(code)];++e.recoveries;if(accepted)++e.accepted;}
 Snapshot read(Code code,unsigned now)const{if(code==Code::none||code>=Code::count)return {};const auto& e=entries_[unsigned(code)];const auto first=e.first.load();const auto count=e.count.load();const bool active=e.active.load();return {code,Effect(e.effect.load()),first,e.last.load(),count,count?((active?now:e.ended.load())-first):0,e.recoveries.load(),e.accepted.load(),active,e.detail.load()};}
 Snapshot latest(unsigned now)const{
  Snapshot chosen{};unsigned age=0xffffffffu;bool global=false;
  for(unsigned i=1;i<unsigned(Code::count);++i){const auto e=read(Code(i),now);if(!e.active||e.effect==Effect::milestone)continue;const bool critical=e.effect==Effect::global;const unsigned candidate_age=now-e.last;
   if(!chosen.count||(critical&&!global)||(critical==global&&candidate_age<=age)){chosen=e;age=candidate_age;global=critical;}}
  return chosen.count?chosen:read(Code(latest_.load()),now);
 }
 void resolve_global(unsigned now){for(unsigned i=1;i<unsigned(Code::count);++i){if(i==unsigned(Code::task_required)||i==unsigned(Code::task_monitor)||i==unsigned(Code::task_competition))continue;if(entries_[i].effect.load()==unsigned(Effect::global))resolve(Code(i),now);}}unsigned total()const{return total_.load();}
};
inline Ledger ledger;
// One checked bounded acquisition. Failure never grants access or gives an unowned mutex.
template<class Mutex> class Guard {Mutex& mutex_;bool owned_;public:explicit Guard(Mutex& m,unsigned timeout=20):mutex_(m),owned_(m.take(timeout)){}~Guard(){if(owned_)mutex_.give();}explicit operator bool()const{return owned_;}Guard(const Guard&)=delete;Guard& operator=(const Guard&)=delete;};
inline bool mechanism_safe(unsigned faults,double temperature,int current,bool valid){return valid&&(faults&~7u)==0&&std::isfinite(temperature)&&temperature>=0&&temperature<50&&current>=0;}
inline bool recoverable(const char* reason,bool driver_owner,bool no_owner){
 const auto eq=[](const char* a,const char* b){while(*a&&*a==*b){++a;++b;}return *a==*b;};
 return ((driver_owner||no_owner)&&(eq(reason,"driver write")||eq(reason,"brake write")||eq(reason,"zero unconfirmed")||eq(reason,"driver entry stop pending")||eq(reason,"driver entry mechanism zero unconfirmed")||eq(reason,"driver entry zero/brake/mode")))||(no_owner&&(eq(reason,"driver heartbeat")||eq(reason,"control lock timeout")||eq(reason,"motor communication")||eq(reason,"motor temperature read")||eq(reason,"motor current read")||eq(reason,"motor protective fault")||eq(reason,"motor temperature")||eq(reason,"motor current")));
}
}