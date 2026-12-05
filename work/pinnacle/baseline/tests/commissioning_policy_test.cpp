#include "commissioning_policy.hpp"
#include <cassert>
#include <iostream>
using namespace robot::commissioning;
constexpr Approval all{true,true,true,true,true,true,true};
BootInput input(std::uint32_t t,bool a=false,bool y=false){return {true,false,true,true,true,a,y,t};}
void hold(HomeConfirmation& gate,Approval permit,std::uint32_t start,std::uint32_t end,bool expected){
    bool accepted=false;for(auto t=start;t<=end;t+=10)accepted=gate.update(permit,input(t,true,true))||accepted;
    assert(accepted==expected);
}
int main(){
    HomeConfirmation locked;assert(!locked.update(approval,input(0)));hold(locked,approval,10,3010,false);
    HomeConfirmation normal;assert(!normal.update(all,input(0)));hold(normal,all,10,2000,false);assert(normal.update(all,input(2010,true,true)));assert(!normal.update(all,input(2020,true,true)));
    HomeConfirmation held;hold(held,all,0,3000,false);assert(!held.update(all,input(3010)));hold(held,all,3020,5020,true);
    HomeConfirmation gap;assert(!gap.update(all,input(0)));hold(gap,all,10,1000,false);assert(!gap.update(all,input(4000,true,true)));hold(gap,all,4010,6000,true);
    HomeConfirmation bad;assert(!bad.update(all,input(0)));hold(bad,all,10,1000,false);auto f=input(1010,true,true);f.disabled=false;assert(!bad.update(all,f));hold(bad,all,1020,4000,false);
    HomeConfirmation disconnect;assert(!disconnect.update(all,input(0)));hold(disconnect,all,10,1000,false);f=input(1010,true,true);f.connected=false;assert(!disconnect.update(all,f));hold(disconnect,all,1020,4000,false);
    HomeConfirmation interrupted;assert(!interrupted.update(all,input(0)));hold(interrupted,all,10,1000,false);assert(!interrupted.update(all,input(1010,true,false)));hold(interrupted,all,1020,3010,false);assert(interrupted.update(all,input(3020,true,true)));
    HomeConfirmation unsafe;assert(!unsafe.update(all,input(0)));f=input(10,true,true);f.neutral=false;assert(!unsafe.update(all,f));hold(unsafe,all,20,3020,false);
    std::cout<<"PASS: 8 boot policy scenarios\n";
}
