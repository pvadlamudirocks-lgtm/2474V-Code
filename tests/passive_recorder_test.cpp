#include "recorder_access.hpp"
#include <cassert>
#include <cstdio>
int main(){using robot::recording::passive_allowed;
 for(unsigned n=0;n<32;++n){bool cal=n&1,field=n&2,auton=n&4,idle=n&8,odom=n&16;
  bool allowed=passive_allowed(cal,field,auton,idle,odom);
  if(allowed){assert(cal);assert(!field);assert(!auton);assert(idle);assert(odom);}
  if(cal&&!field&&!auton&&idle&&odom)assert(allowed);
 }
 assert(passive_allowed(true,false,false,true,true));
 assert(!passive_allowed(true,true,false,true,true));
 assert(!passive_allowed(true,false,true,true,true));
 assert(!passive_allowed(true,false,false,false,true));
 assert(!passive_allowed(false,false,false,true,true));
 puts("PASS passive evidence gate: all32 mode/owner/localization combinations, no powered authority");
}
