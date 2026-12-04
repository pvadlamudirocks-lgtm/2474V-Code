#include "pitch_recovery.hpp"
#include <cassert>
#include <cstdio>
using namespace robot::commissioning;
int main(){static_assert(!LiveRecovery::active_enabled);LiveRecovery l;
 for(int pitch:{-20,0,20})for(bool held:{false,true})for(int forward:{-80,0,80}){
  DriveInput in{true,true,false,forward,0};DriveOutput request{1234,-4321,true};AntiTipMonitor::Sample sample{true,true,double(pitch),0,30,0,100};
  const auto d=l.apply(in,request,held,true,sample,100);assert(!d.owns&&d.output.left==request.left&&d.output.right==request.right&&l.arm()==LiveRecovery::Arm::locked);
 }
 std::puts("PASS retired legacy LiveRecovery stays pass-through; no arming or motor ownership");
}