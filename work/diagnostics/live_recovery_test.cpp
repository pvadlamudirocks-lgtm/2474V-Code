#include "pitch_recovery.hpp"
#include <cassert>
#include <iostream>
using namespace robot::commissioning;
using S=AntiTipMonitor::Sample;
using L=LiveRecovery;
static DriveInput neutral{true,true,false,0,0},fwd{true,true,false,80,0};
static DriveOutput stopped{0,0,true},drive{7559,7559,true},brake{-600,-600,true};
static S sample(unsigned t,double p=.85,double rate=0){return {true,true,p,0,rate,0,t};}
static void arm(L& l,unsigned t){assert(!l.apply(neutral,stopped,false,true,sample(t),t).owns);assert(!l.apply(neutral,stopped,true,true,sample(t+10),t+10).owns);assert(l.arm()==L::Arm::armed);assert(l.apply(fwd,drive,true,true,sample(t+20),t+20).output.left==drive.left);}
int main(){
 L l; auto d=l.apply(fwd,drive,false,true,sample(10,6.85,30),10);assert(d.output.left==drive.left&&!d.owns);
 d=l.apply(neutral,stopped,true,true,sample(20,6.85,30),20);assert(!d.owns);
 arm(l,100);d=l.apply(fwd,drive,true,true,sample(130,6.85,30),130);assert(d.output.left==drive.left&&!d.owns);
 d=l.apply(neutral,brake,true,true,sample(140,6.85,30),140);assert(d.owns&&d.output.left==1500&&d.output.right==1500);
 d=l.apply(neutral,brake,true,true,sample(190,4.85),190);assert(d.owns&&d.output.left==720);
 d=l.apply(neutral,brake,true,true,sample(240,2.85),240);assert(!d.owns&&l.arm()==L::Arm::spent);
 assert(!l.apply(neutral,brake,true,true,sample(250,6.85,30),250).owns);
 arm(l,300);d=l.apply(neutral,brake,true,true,sample(340,-5.15,-30),340);assert(d.owns&&d.output.left==-1500&&d.output.right==-1500);
 auto stop=neutral;stop.held=true;d=l.apply(stop,stopped,true,true,sample(350,-5.15,-30),350);assert(!d.owns&&!d.output.active&&d.output.left==0&&d.output.right==0);
 assert(!l.apply(neutral,stopped,true,true,sample(360,-5.15,-30),360).owns);
 arm(l,400);l.apply(neutral,brake,true,true,sample(440,6.85,30),440);d=l.apply(neutral,brake,false,true,sample(450,6.85,30),450);assert(!d.owns);
 arm(l,500);l.apply(neutral,brake,true,true,sample(540,6.85,30),540);d=l.apply(fwd,drive,true,true,sample(550,6.85,30),550);assert(!d.owns&&d.output.left==drive.left);
 arm(l,600);l.apply(neutral,brake,true,true,sample(640,6.85,30),640);d=l.apply(neutral,brake,true,true,sample(640,6.85,30),720);assert(!d.owns);
 arm(l,800);l.apply(neutral,brake,true,true,sample(840,6.85,30),840);d=l.apply(neutral,brake,true,true,sample(990,6.85,30),990);assert(!d.owns);
 arm(l,1100);d=l.apply(neutral,brake,true,true,sample(1700,6.85,30),1700);assert(!d.owns);
 arm(l,1800);d=l.apply(neutral,brake,true,false,sample(1840,6.85,30),1840);assert(!d.owns);
 arm(l,1900);auto turning=fwd;turning.turn=20;assert(!l.apply(turning,{10000,4000,true},true,true,sample(1940,6.85,30),1940).owns);assert(l.arm()==L::Arm::spent);
 arm(l,2000);l.apply(neutral,brake,true,true,sample(2040,6.85,30),2040);stop=neutral;stop.allowed=false;assert(!l.apply(stop,stopped,true,true,sample(2050,6.85,30),2050).output.active);
 std::cout<<"integrated live gate tests PASS\n";
}
