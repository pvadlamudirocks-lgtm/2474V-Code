#include "quiet_match.hpp"
#include "continuity.hpp"
#include "telemetry_queue.hpp"
#include "powered_test_menu.hpp"
#include "pros/rtos.hpp"
#include "pros/misc.hpp"
#include <atomic>
#include <cstdarg>
#include <unistd.h>
namespace telemetry {
namespace {
pros::Mutex mutex;Queue<64,1024> queue;
std::atomic<unsigned> dropped{0},truncated{0},failures{0},queued{0};
// Independent, bounded capture. No serial writes or blocking waits on the
// competition/control task. A full buffer is reported, never silently wrapped.
constexpr unsigned replay_capacity=512, replay_width=320;
pros::Mutex capture_mutex;
std::array<std::array<char,replay_width>,replay_capacity> capture{};
unsigned capture_count=0;
// Cached final result and return reason; repeat only while disabled. No host handshake.
char latest_result[replay_width]{},latest_return[replay_width]{};
std::atomic<unsigned> capture_generation{0}, capture_lost{0};
std::atomic<bool> capture_active{false}, capture_valid{false}, replay_requested{false};
bool capture_prefix(const char* s){
    {
        for(const char* prefix:{"SIMPLE ","SENSOR HEALTH ","TEST ","QUAL ","QUALIFICATION ","OFFSET ","MOTION ","OVERLAP ","LIFT SAMPLE ","LIFT RESULT ","LIFT HOLD ","AUTON ENTRY ","AUTON BLOCK ","DRIVE THERMAL ","MOTOR PROTECTIVE FAULT "})
            if(std::strncmp(s,prefix,std::strlen(prefix))==0)return true;
    }
    for(const char* prefix:{"PINNACLE ","SCHOOL PRELOAD ","LIFT TEST ","LIFT CONTROL ","MODE STATUS ","SLOTS12 ","MODE DISPATCH AUTON ","MODE AUTON RETURN ","AUTON ENTRY BLOCK:","PRELOAD STATIONARY "})
        if(std::strncmp(s,prefix,std::strlen(prefix))==0)return true;
    return false;
}
void capture_record(const char* line){
    if(!capture_active.load()||!capture_prefix(line))return;
    if(!capture_mutex.take(0)){++capture_lost;return;}
    if(capture_active.load()){
        const auto n=std::strlen(line);
        if constexpr(robot::quiet_match::enabled){
            if(std::strncmp(line,"QUAL RESULT ",12)==0||std::strncmp(line,"QUAL BLOCK ",11)==0||
               std::strncmp(line,"SIMPLE END ",11)==0||std::strncmp(line,"AUTON BLOCK:",12)==0||
               std::strncmp(line,"AUTON ENTRY BLOCK:",18)==0)
                std::snprintf(latest_result,sizeof(latest_result),"%s",line);
            if(std::strncmp(line,"MODE AUTON RETURN ",18)==0)
                std::snprintf(latest_return,sizeof(latest_return),"%s",line);
        }
        if(capture_count==replay_capacity||n>=replay_width)++capture_lost;
        else {std::memcpy(capture[capture_count].data(),line,n+1);++capture_count;}
    }
    capture_mutex.give();
}
bool output(const char* data){std::size_t sent=0,length=std::strlen(data);for(unsigned attempt=0;sent<length&&attempt<4;++attempt){const auto n=::write(STDOUT_FILENO,data+sent,length-sent);if(n<=0){++failures;return false;}sent+=n;}if(sent<length){++failures;return false;}return true;}
// Only the existing low-priority serial writer performs replay I/O.
void replay_auton(){
    if constexpr(robot::quiet_match::enabled)if(!pros::competition::is_disabled())return;
    if(capture_active.load()||(!pros::competition::is_disabled()&&pros::competition::is_autonomous())){output("\nAUTON_REPLAY BUSY: retry D after autonomous\n");return;}
    if(!capture_valid.load()){output("\nAUTON_REPLAY EMPTY: run autonomous first\n");return;}
    if(!capture_mutex.take(0)){output("\nAUTON_REPLAY BUSY: retry D\n");return;}
    const unsigned generation=capture_generation.load(), count=capture_count, lost=capture_lost.load();
    capture_mutex.give();
    char row[replay_width+64];
    std::snprintf(row,sizeof(row),"\nAUTON_REPLAY_BEGIN run=%u records=%u capture_lost=%u\n",generation,count,lost);
    if(!output(row))return;
    for(unsigned i=0;i<count;++i){
        if(capture_active.load()||capture_generation.load()!=generation||(!pros::competition::is_disabled()&&(robot::quiet_match::enabled||pros::competition::is_autonomous())))return;
        char line[replay_width];
        if(!capture_mutex.take(0))return;
        const bool same=capture_valid.load()&&capture_generation.load()==generation&&i<capture_count;
        if(same)std::memcpy(line,capture[i].data(),sizeof(line));
        capture_mutex.give();
        if(!same)return;
        // Add sequence identifiers; the original record is retained verbatim.
        std::snprintf(row,sizeof(row),"REPLAY %u/%u %s",i+1,count,line);
        if(!output(row))return;
        pros::delay(robot::quiet_match::enabled?20:100); // paced read-only transfer
    }
    std::snprintf(row,sizeof(row),"AUTON_REPLAY_END run=%u records=%u capture_lost=%u\n",generation,count,lost);
    output(row);
}
// Copy under capture mutex, release before serial writes.
void repeat_result(){
    if(!pros::competition::is_disabled()||capture_active.load()||!capture_valid.load())return;
    char result[replay_width]{},returned[replay_width]{};
    unsigned generation=0,lost=0,count=0;
    if(!capture_mutex.take(0))return;
    if(capture_valid.load()&&!capture_active.load()){
        std::memcpy(result,latest_result,sizeof(result));std::memcpy(returned,latest_return,sizeof(returned));
        generation=capture_generation.load();lost=capture_lost.load();count=capture_count;
    }
    capture_mutex.give();
    if(!generation||!pros::competition::is_disabled()||capture_active.load())return;
    char summary[replay_width*2+128];
    std::snprintf(summary,sizeof(summary),"LAST RUN %u records=%u lost=%u (D=optional full log)\n%s%s",generation,count,lost,result,returned);
    output(summary);
}
void writer(void*){
 unsigned last=0,summary_at=0;bool resync=false;for(;;){char line[1024];bool have=false;
  if(replay_requested.exchange(false)){replay_auton();resync=true;continue;}
  if(mutex.take(0)){have=queue.pop(line);queued=queue.size();mutex.give();}
  if(have){if(resync)resync=!output("\nLOG_RESYNC preceding record incomplete\n");if(!resync)resync=!output(line);else ++dropped;} // terminal blocks only this task, never a held application lock
  if constexpr(robot::quiet_match::enabled){
      if(pros::millis()-summary_at>=5000u){summary_at=pros::millis();repeat_result();}
  }
  if((!robot::quiet_match::enabled||dropped.load()||truncated.load()||failures.load())&&pros::millis()-last>=(robot::quiet_match::enabled?30000u:10000u)&&!resync){last=pros::millis();char status[160];std::snprintf(status,sizeof(status),"LOG_STATS dropped=%u truncated=%u write_failures=%u queued=%u\n",dropped.load(),truncated.load(),failures.load(),queued.load());resync=!output(status);}
  pros::delay(have?2:10);
 }
}
}
void initialize(){static pros::Task task(writer,nullptr,TASK_PRIORITY_DEFAULT-2,TASK_STACK_DEPTH_DEFAULT,"bounded serial");if(!static_cast<pros::task_t>(task)){static bool noted=false;if(!noted){noted=true;robot::continuity::ledger.note(robot::continuity::Code::task_serial,pros::millis(),robot::continuity::Effect::local);}}}
Stats stats(){return {dropped.load(),truncated.load(),failures.load(),queued.load()};}
void begin_auton_capture(){
    capture_active=false;capture_valid=false;++capture_generation;
    if(!capture_mutex.take(0))return;
    capture_count=0;latest_result[0]=0;latest_return[0]=0;capture_lost=0;capture_valid=true;capture_active=true;
    capture_mutex.give();
}
void end_auton_capture(){capture_active=false;}
void request_auton_replay(){replay_requested=true;}
int printf(const char* format,...){
 // Suppress only the repetitive driver trace in the isolated test build.
 // Motor safety, sampling, motion records and competition code are unchanged.
 if constexpr(robot::test_menu::enabled||robot::quiet_match::enabled){if(std::strncmp(format,"DRV ",4)==0)return 0;}
 char line[1024];va_list args;va_start(args,format);const int n=std::vsnprintf(line,sizeof(line),format,args);va_end(args);
 if(n<0||std::size_t(n)>=sizeof(line)){++truncated;++dropped;return -1;}
 for(int i=0;i<n;++i)if(line[i]!='\n'&&line[i]!='\r'&&(static_cast<unsigned char>(line[i])<32||static_cast<unsigned char>(line[i])>126))line[i]='?';
 capture_record(line); // before live-serial queue admission
 // Detailed individual motor samples stay in RAM; a compact speed trace streams live.
 if constexpr(robot::quiet_match::enabled){
     if(std::strncmp(line,"QUAL MOTOR ",11)==0&&std::strncmp(line,"QUAL MOTOR EVIDENCE",19)!=0)return n;
 }
 if(!mutex.take(0)){++dropped;return -1;}
 const bool ok=queue.push(line);queued=queue.size();mutex.give();if(!ok){++dropped;return -1;}return n;
}
}
