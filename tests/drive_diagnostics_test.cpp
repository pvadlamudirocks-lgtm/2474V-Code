#include "driver_heading_hold.hpp"
#include "driver_control.hpp"
#include "drive_diagnostics.hpp"
#include "diagnostics_ascii.hpp"
#include "frozen_heading_hold.hpp"
#include <cassert>
#include <climits>
#include <limits>
#include <string>
#include <vector>
#include <thread>
#include <iostream>
using namespace robot::commissioning;
using namespace robot::diagnostics;
std::vector<std::string> lines;
std::size_t sink(const char* p,std::size_t n){assert(n<192);assert(n>0&&p[n-1]=='\n');for(unsigned i=0;i<n;++i)assert(p[i]=='\n'||(p[i]>=32&&p[i]<=126));lines.emplace_back(p,n);return n;}
std::size_t broken(const char*,std::size_t){return 0;}
int main(){
    HeadingHold current;FrozenHeadingHold frozen;
    unsigned time=0,rng=12345;unsigned comparisons=0;
    auto compare=[&](DriveInput in,DriveOutput out,double yaw,unsigned dt){
        time+=dt;const auto actual=current.apply(in,out,yaw,time),expected=frozen.apply(in,out,yaw,time);
        if(HeadingHold::enabled&&!HeadingHold::speed_priority){assert(actual.left==expected.left&&actual.right==expected.right&&actual.active==expected.active);assert(current.engaged()==frozen.engaged());assert(current.correction()==frozen.correction());}
        else if(HeadingHold::enabled){assert(actual.active==out.active);assert(std::abs(actual.left)<=12000&&std::abs(actual.right)<=12000);if(current.engaged()&&dt)assert(actual.left-actual.right==2*current.correction());}
        else {assert(actual.left==out.left&&actual.right==out.right&&actual.active==out.active);assert(!current.engaged()&&current.correction()==0);}
        ++comparisons;
    };
    for(int y=-127;y<=127;++y)for(int x=-127;x<=127;++x){auto m=robot::driver::arcade_mix(y,x);assert(m);compare({true,true,false,y,x},{robot::driver::command_to_mv(m->left),robot::driver::command_to_mv(m->right),true},(y+x)*0.01,10);}
    for(int direction:{-1,1})for(int power:{15,30,80,127})for(int i=0;i<500;++i){const int mv=robot::driver::command_to_mv(direction*power);compare({true,true,false,direction*power,0},{mv,mv,true},std::remainder(i*0.07,360.0),10);}
    for(int i=0;i<50000;++i){rng=rng*1664525u+1013904223u;int y=int(rng%255)-127;compare({bool(rng&1),bool(rng&2),bool(rng&4),y,int(rng%13)-6},{y*90,y*90,bool(rng&8)},rng%101==0?NAN:std::remainder(double(rng%72000)/100,360),rng%73);}
    compare({true,true,false,80,0},{12000,12000,true},NAN,10);
    if constexpr(HeadingHold::enabled&&HeadingHold::speed_priority){
        HeadingHold forward,reverse;
        forward.apply({true,true,false,80,0},{8000,8000,true},0,100);
        const auto f=forward.apply({true,true,false,80,0},{8000,8000,true},1,110);
        assert(f.left==8000&&f.right==8454&&forward.correction()==-227);
        reverse.apply({true,true,false,-80,0},{-8000,-8000,true},0,100);
        const auto r=reverse.apply({true,true,false,-80,0},{-8000,-8000,true},1,110);
        assert(r.left==-8454&&r.right==-8000&&reverse.correction()==-227);
    }
    AsciiFormatter f(sink);
    f.line("LL_DRIVE type=TEST seq=%u ms=%u port=6 a=%d b=%f c=nan\n",UINT_MAX,UINT_MAX,INT_MIN,123.456);
    for(auto& s:lines){assert(s.find("type=TEST")!=std::string::npos);assert(s.find("seq=4294967295")!=std::string::npos);assert(s.find("part=")!=std::string::npos);}
    lines.clear();std::string tokens="LL_DRIVE type=TEST seq=1 ms=1";for(int i=0;i<60;++i)tokens+=" value=1234567890";f.line("%s\n",tokens.c_str());assert(lines.size()>1);for(auto& s:lines)assert(s.find("type=TEST seq=1 ms=1")!=std::string::npos);
    auto errors=f.format_errors;lines.clear();f.line("%s",std::string(2100,'x').c_str());assert(f.format_errors==++errors&&lines.empty());
    f.line("LL_DRIVE type=TEST seq=1 ms=1 bad=%s\n",std::string(200,'x').c_str());assert(f.format_errors==++errors&&lines.empty());
    f.line("LL_DRIVE type=TEST seq=1 ms=1 bad=\t\n");assert(f.format_errors==++errors&&lines.empty());
    f.line("LL_DRIVE type=TEST seq=1 ms=1 bad=\ninside\n");assert(f.format_errors==++errors&&lines.empty());
    AsciiFormatter bad(broken);bad.line("LL_DRIVE type=TEST seq=1 ms=1 v=0\n");assert(bad.io_errors==1);
    Mailbox<Command> box;Command value{};assert(!box.read(value));box.publish({123,456,1,0});assert(box.read(value)&&value.ms==123&&value.mv==456);
    std::atomic<bool> done=false;std::thread writer([&]{for(int i=1;i<=100000;++i)box.publish({unsigned(i),i,i,i});done=true;});
    unsigned coherent=0;while(!done){if(box.read(value)&&value.ms!=123){assert(value.ms==unsigned(value.mv)&&value.mv==value.result&&value.result==value.error);++coherent;}}writer.join();
    std::cout<<"PASS hh="<<HeadingHold::enabled<<" frozen comparisons="<<comparisons<<" formatter bounds/ASCII/errors and atomic mailbox stress="<<coherent<<"\n";
}
