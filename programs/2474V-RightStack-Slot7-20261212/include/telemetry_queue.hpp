#pragma once
#include <array>
#include <cstddef>
#include <cstdio>
#include <cstring>
namespace telemetry {
template<std::size_t N,std::size_t Size> class Queue {
 std::array<std::array<char,Size>,N> records_{};std::size_t head_=0,count_=0;
public:
 bool push(const char* s){if(count_==N||std::strlen(s)>=Size)return false;std::snprintf(records_[(head_+count_)%N].data(),Size,"%s",s);++count_;return true;}
 bool pop(char* out){if(!count_)return false;std::memcpy(out,records_[head_].data(),Size);head_=(head_+1)%N;--count_;return true;}
 std::size_t size()const{return count_;}
};
struct Stats{unsigned dropped=0,truncated=0,write_failures=0,queued=0;};
void initialize();
int printf(const char*,...) __attribute__((format(printf,1,2)));
Stats stats();
// Diagnostic-only capture of the last autonomous period in RAM.
void begin_auton_capture();
void end_auton_capture();
void request_auton_replay();
}
