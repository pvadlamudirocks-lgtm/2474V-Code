#include <cassert>
#include <iostream>
#include "school_route_under_test.hpp"
unsigned n(const char* kind){unsigned count=0;for(auto& e:route_test::events)if(e.kind==kind)++count;return count;}
int main(){static_assert(robot::competition::selected==robot::competition::Profile::match_preload);static_assert(robot::competition::duration(robot::competition::selected)==15000);using namespace route_test;robot::auton::Routine r;t62_school::preloadFallback(r);assert(n("fast")==1&&n("open")==1&&n("close")==0);assert(n("turn")==0);bool sawfast=false;for(auto& e:events){if(e.kind=="fast"){sawfast=true;assert(std::abs(e.pose.x+13.747)<.002&&std::abs(e.pose.y-15.801)<.002);}if(e.kind=="open")assert(sawfast&&std::abs(e.lift-38.41)<.002);}assert(events.back().kind=="retreat");std::cout<<"PASS explicit curve route: one continuous preload call, unchanged scoring anchor/height and retreat, no redundant native turns\n";}
