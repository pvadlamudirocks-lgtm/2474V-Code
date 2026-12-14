#include "commissioning_drive_policy.hpp"
#include "imu_readiness.hpp"
#include "runtime_interlock.hpp"
#include <cassert>
#include <iostream>
using namespace robot::commissioning;
using robot::integration::OutputInterlock;
int main(){
 static_assert(imu_status_ready(18)&&!imu_status_ready(19)&&!imu_status_ready(255)&&!imu_status_ready(0xffffffffu));
 DrivePolicy p;auto step=[&](bool held,int f,int t,unsigned now,bool allowed=true,bool valid=true){return p.step({valid,allowed,held,f,t},now);};
 assert(!step(true,127,0,0).active);assert(!step(true,0,0,10).active);
 assert(!step(false,0,0,20).active);assert(!step(true,100,0,30).active);assert(!step(true,0,0,40).active);
 step(false,0,0,50);assert(step(true,0,0,60).active);
 auto a=step(true,127,0,70);assert(a.left==2500&&a.right==2500);
 a=step(true,-127,0,80);assert(a.left==-2500&&a.right==-2500);
 a=step(true,0,127,90);assert(a.left==2500&&a.right==-2500);
 a=step(true,127,127,100);assert(a.left==2500&&a.right==0);
 a=step(true,5,-5,110);assert(a.left==0&&a.right==0);
 a=step(true,127,0,1560);assert(!a.active&&!a.left&&!a.right);
 assert(!step(true,0,0,1570).active);step(false,0,0,1580);assert(step(true,0,0,1590).active);
 assert(!step(false,127,0,1600).active);assert(!step(true,0,0,1610).active);
 step(false,0,0,1620);step(true,0,0,1630);assert(!step(true,127,0,1640,false).active);
 assert(!step(true,0,0,1650).active);step(false,0,0,1660);step(true,0,0,1670);assert(!step(true,127,0,1680,true,false).active);
 p.reset();step(false,0,0,0xfffffff0);step(true,0,0,0xfffffff5);assert(step(true,127,0,10).active);assert(!step(true,127,0,1500).active);
 OutputInterlock g;assert(g.arm(10));g.monitor(109);assert(g.permitted());g.monitor(110);assert(!g.permitted());
 OutputInterlock h;assert(h.arm(10));h.deadline(10,1650);h.heartbeat(1659);h.monitor(1660);assert(h.fault()==OutputInterlock::Fault::deadline);
 std::cout<<"PASS: IMU status masks, deadman, neutral start, clamp, direction, release, disable, disconnect, timeout, clock wrap, watchdog\n";
}
