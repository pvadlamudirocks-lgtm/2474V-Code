#include "motor_health.hpp"
#include <cassert>
#include <cstring>
#include <cstdio>
using namespace robot::motor_health;
Sample good(int p=2){Sample s;s.port=p;s.device=1;s.ms=100;s.rpm=100;s.current=500;s.temperature=30;s.voltage=6000;s.position=5;s.request=6000;s.request_kind=1;s.request_ok=1;return s;}
int main(){
 for(unsigned f=0;f<16;++f){auto s=good();s.faults=f;auto d=classify(s);assert(std::strlen(fault_name(f))>0);if(f&10)assert(d.electrical&&!d.power_available);}
 assert(!std::strcmp(fault_name(2),"HB")&&!std::strcmp(fault_name(6),"HB+OC"));
 for(unsigned f:{2u,6u}){auto s=good();s.flags=f;assert(classify(s).power_available&&!classify(s).electrical);s.faults=f;assert(!classify(s).power_available&&classify(s).electrical);s.rpm=600;assert(!classify(s).power_available);}
 auto s=good();s.faults=2;s.errors=1;assert(classify(s).state==State::telemetry);publish(2,s);assert(!active(3));s=good(3);s.faults=6;publish(2,s);assert(!active(3));assert(classify(s).electrical&&!classify(s).power_available);danger(3,s.faults,true);assert(active(3));s.faults=0;publish(2,s);assert(active(3));danger(3,0,false);assert(active(3));danger(3,0,true);assert(!active(3)&&fault_history_mask[2]==6);
 s=good();s.device=0;assert(classify(s).state==State::disconnected);s.errors=128;assert(classify(s).state==State::telemetry);
 s=good();s.rpm=0;assert(classify(s).state==State::no_motion&&classify(s).power_available);s.temperature=65;assert(!classify(s).power_available);s=good();s.current=2501;assert(!classify(s).power_available);s=good();s.faults=4;assert(classify(s).power_available&&classify(s).state==State::overcurrent);s=good();s.flags=64;assert(classify(s).power_available&&!std::strcmp(flag_name(s.flags),"?"));
 Authority a;assert(reduced_drive_rejection(a,false));a.healthy={true,true,true,false};assert(!std::strcmp(reduced_drive_rejection(a,false),"asymmetric authority"));a.healthy={true,false,true,false};assert(reduced_drive_rejection(a,false));a.isolated=a.drag_verified=a.balanced_verified=a.limits_qualified=true;assert(reduced_drive_rejection(a,false));a.manual_qualified=true;assert(!reduced_drive_rejection(a,false));assert(reduced_drive_rejection(a,true));a.localization=a.clearance=a.autonomous_qualified=true;assert(!reduced_drive_rejection(a,true));static_assert(!reduced_drive_implementation_qualified);a.healthy={true,true,false,false};assert(!std::strcmp(reduced_drive_rejection(a,true),"no bilateral authority"));
 ReadBudget b;assert(b.take(0)&&b.take(20)&&b.take(40)&&!b.take(60)&&b.take(1040));
 std::puts("PASS faults vs flags2/6, all masks, latches/API errors, no-motion uncertainty, thermal/current and bilateral/asymmetric/simultaneous degraded-drive qualification gates");
}