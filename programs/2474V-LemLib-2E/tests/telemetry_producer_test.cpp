#include "telemetry_queue.hpp"
#include "pros/rtos.hpp"
#include <cassert>
#include <string>
#include <cstdio>
int main(){telemetry::initialize();for(int i=0;i<64;++i)assert(telemetry::printf("record %d\n",i)>0);assert(telemetry::stats().queued==64);assert(telemetry::printf("overflow\n")==-1);assert(telemetry::stats().dropped==1);std::string huge(2000,'x');assert(telemetry::printf("%s",huge.c_str())==-1);assert(telemetry::stats().truncated==1);pros::fail_take=true;assert(telemetry::printf("contention\n")==-1);assert(telemetry::stats().dropped==3);std::puts("PASS producer works without writer/terminal; bounded full/contention/truncation failures counted");}
