#include <cassert>
#include <cstdio>
#include <initializer_list>
namespace pros {enum class MotorGears{blue};enum class MotorUnits{rotations};}
struct Group{bool gearing=true,units=true,tare=true;int gear_calls=0,units_calls=0,tare_calls=0;
 int set_gearing_all(pros::MotorGears){++gear_calls;return gearing?1:-1;}
 int set_encoder_units_all(pros::MotorUnits){++units_calls;return units?1:-1;}
 int tare_position_all(){++tare_calls;return tare?1:-1;}};
namespace hw {Group left,right;}
bool drive_feedback_ready=false;
template<class F> bool checked_write(F f){return f()==1;}
void actual_setup(){
#include "encoder_setup_under_test.hpp"
}
int main(){hw::left={};hw::right={};actual_setup();assert(drive_feedback_ready);
 for(int side=0;side<2;++side)for(int failure=0;failure<3;++failure){hw::left={};hw::right={};drive_feedback_ready=true;
  Group& g=side?hw::right:hw::left;if(failure==0)g.gearing=false;if(failure==1)g.units=false;if(failure==2)g.tare=false;
  actual_setup();assert(!drive_feedback_ready);assert(hw::left.gear_calls==1&&hw::right.gear_calls==1);assert(hw::left.units_calls==1&&hw::right.units_calls==1);assert(hw::left.tare_calls==1&&hw::right.tare_calls==1);
 }
 puts("PASS actual encoder setup: all6 group/gearing/units/tare failures select feedback-unavailable fallback without aborting startup or motor output");
}
