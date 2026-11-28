#include "pitch_recovery.hpp"
#include <cassert>
#include <iostream>
using namespace robot::commissioning;
using B=BenchRecovery;using S=PitchRecovery::State;
static AntiTipMonitor::Sample real(std::uint32_t t){return {true,true,0.85,0,0,0,t};}
static DriveInput neutral{true,true,false,0,0},fwd{true,true,false,60,0},rev{true,true,false,-60,0};
static void arm(B& b,std::uint32_t t){assert(b.apply(neutral,false,true,real(t),t).output.left==0);assert(b.apply(neutral,true,true,real(t+10),t+10).output.left==0);}
int main(){
 static_assert(!PitchRecovery::active_enabled);
 B b;assert(b.apply(fwd,true,true,real(10),10).output.left==0);arm(b,100);
 auto d=b.apply(fwd,true,true,real(120),120);assert(d.proposed_mv==1500&&d.output.left==1500&&d.output.right==1500);
 d=b.apply(fwd,true,true,real(170),170);assert(d.proposed_mv==720&&d.output.left==720);
 d=b.apply(fwd,true,true,real(220),220);assert(d.output.left==0&&!d.owns);
 assert(b.apply(fwd,true,true,real(240),240).output.left==0);arm(b,300);
 d=b.apply(rev,true,true,real(320),320);assert(d.output.left==-1500&&d.output.right==-1500);
 d=b.apply(rev,false,true,real(330),330);assert(d.output.left==0);
 assert(b.apply(rev,true,true,real(340),340).output.left==0);arm(b,400);
 b.apply(fwd,true,true,real(420),420);auto stop=fwd;stop.held=true;
 assert(!b.apply(stop,true,true,real(430),430).output.active);assert(b.apply(fwd,true,true,real(440),440).output.left==0);
 arm(b,500);b.apply(fwd,true,true,real(520),520);assert(!b.apply(fwd,true,true,real(520),600).output.active);
 arm(b,700);b.apply(fwd,true,true,real(720),720);assert(!b.apply(fwd,true,false,real(730),730).output.active);
 arm(b,800);b.apply(fwd,true,true,real(820),820);assert(b.apply(rev,true,true,real(830),830).output.left==0);
 arm(b,900);b.apply(fwd,true,true,real(920),920);assert(b.apply(fwd,true,true,real(1070),1070).output.left==0);
 arm(b,1100);b.apply(fwd,true,true,real(1120),1120);stop=fwd;stop.allowed=false;assert(!b.apply(stop,true,true,real(1130),1130).output.active);
 PitchRecovery p;auto q=p.apply(fwd,{12000,12000,true},{true,true,6.85,0,30,0,100},100);assert(q.proposed_mv==1500);q=p.apply(fwd,{12000,12000,true},{true,true,2.85,0,0,0,110},110);assert(q.output.left==12000&&!q.owns); // no prolonged driver lockout in core
 std::cout<<"bench recovery tests PASS\n";
}
