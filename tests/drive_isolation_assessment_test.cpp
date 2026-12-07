#include "motor_health.hpp"
#include <cassert>
#include <cstring>
#include <cstdio>
int main(){using namespace robot::motor_health;
 for(unsigned mask=0;mask<16;++mask){Authority a;for(unsigned i=0;i<4;++i)a.healthy[i]=mask&(1u<<i);
 a.isolated=a.drag_verified=a.balanced_verified=a.limits_qualified=a.manual_qualified=a.autonomous_qualified=a.localization=a.clearance=true;
 unsigned l=a.healthy[0]+a.healthy[1],r=a.healthy[2]+a.healthy[3];const char* reason=reduced_drive_rejection(a,false);
 if(!l||!r)assert(reason&&!std::strcmp(reason,"no bilateral authority"));
 else if(l!=r)assert(reason&&!std::strcmp(reason,"asymmetric authority"));
 else assert(!reason);
 a.manual_qualified=false;if(l&&l==r)assert(reduced_drive_rejection(a,false));
 a.clearance=false;assert(reduced_drive_rejection(a,true));
 }
 static_assert(!reduced_drive_implementation_qualified);
 puts("PASS all16 availability masks: no-side/asymmetric rejection; matched pairs remain qualification candidates only; reduced output stays OFF");
}
