#include "continuity.hpp"
#include "telemetry_queue.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <cstdarg>
#include <unistd.h>
namespace telemetry {
namespace {
pros::Mutex mutex;Queue<64,1024> queue;
std::atomic<unsigned> dropped{0},truncated{0},failures{0},queued{0};
bool output(const char* data){std::size_t sent=0,length=std::strlen(data);for(unsigned attempt=0;sent<length&&attempt<4;++attempt){const auto n=::write(STDOUT_FILENO,data+sent,length-sent);if(n<=0){++failures;return false;}sent+=n;}if(sent<length){++failures;return false;}return true;}
void writer(void*){
 unsigned last=0;bool resync=false;for(;;){char line[1024];bool have=false;
  if(mutex.take(0)){have=queue.pop(line);queued=queue.size();mutex.give();}
  if(have){if(resync)resync=!output("\nLOG_RESYNC preceding record incomplete\n");if(!resync)resync=!output(line);else ++dropped;} // terminal blocks only this task, never a held application lock
  if(pros::millis()-last>=1000&&!resync){last=pros::millis();char status[160];std::snprintf(status,sizeof(status),"LOG_STATS dropped=%u truncated=%u write_failures=%u queued=%u\n",dropped.load(),truncated.load(),failures.load(),queued.load());resync=!output(status);}
  pros::delay(have?2:10);
 }
}
}
void initialize(){static pros::Task task(writer,nullptr,TASK_PRIORITY_DEFAULT-2,TASK_STACK_DEPTH_DEFAULT,"bounded serial");if(!static_cast<pros::task_t>(task)){static bool noted=false;if(!noted){noted=true;robot::continuity::ledger.note(robot::continuity::Code::task_serial,pros::millis(),robot::continuity::Effect::local);}}}
Stats stats(){return {dropped.load(),truncated.load(),failures.load(),queued.load()};}
int printf(const char* format,...){
 char line[1024];va_list args;va_start(args,format);const int n=std::vsnprintf(line,sizeof(line),format,args);va_end(args);
 if(n<0||std::size_t(n)>=sizeof(line)){++truncated;++dropped;return -1;}
 for(int i=0;i<n;++i)if(line[i]!='\n'&&line[i]!='\r'&&(static_cast<unsigned char>(line[i])<32||static_cast<unsigned char>(line[i])>126))line[i]='?';
 if(!mutex.take(0)){++dropped;return -1;}
 const bool ok=queue.push(line);queued=queue.size();mutex.give();if(!ok){++dropped;return -1;}return n;
}
}
