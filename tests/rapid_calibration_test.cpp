#include "rapid_calibration.hpp"
#include "dashboard_view.hpp"
#include "telemetry_queue.hpp"
#include <cassert>
#include <cstring>
#include <cstdio>
int main(){
 telemetry::Queue<2,16> q;char out[16];assert(q.push("one")&&q.push("two")&&!q.push("three"));assert(q.pop(out)&&!std::strcmp(out,"one"));assert(q.push("three"));assert(q.pop(out)&&!std::strcmp(out,"two"));assert(q.pop(out)&&!std::strcmp(out,"three"));assert(!q.pop(out));assert(!q.push("1234567890123456"));
 rapid::Workflow w;rapid::Capture c{1,100,{1,2,359},42,0,true,false};assert(!w.accept(c));assert(w.latest.id==1&&w.history_count==1);assert(w.undo()==1&&w.latest.id==0);w.guided=true;w.reset();assert(w.accept(c)&&w.step==0);c.stationary=true;assert(!w.accept(c)&&w.step==1);c.valid=false;assert(w.accept(c)&&w.step==1);c.valid=true;
 for(unsigned i=1;i<25;++i){c.id=i+1;c.ms+=100;c.stationary=!rapid::steps[i].moving;assert(!w.accept(c));}assert(w.step==25&&w.accept(c));assert(w.undo()==25&&w.step==24);assert(!w.accept(c)&&w.step==25);
 const unsigned trial=w.trial;w.reset();assert(w.trial==trial+1&&w.step==0);c.pose.x=NAN;assert(w.accept(c)&&w.step==0);
 auto p=dashboard::local(0,1,0,0);assert(p.x==360&&p.y==136);p=dashboard::corner(0,0,90,0,12);assert(p.x==384&&p.y==138);assert(!dashboard::visible(dashboard::local(NAN,0,0,0)));
 assert(!dashboard::visible(dashboard::local(1e300,0,0,0))); dashboard::Field f;assert(!dashboard::valid(f));f.surveyed=true;f.min_x=-72;f.max_x=72;f.min_y=-72;f.max_y=72;assert(!dashboard::valid(f));f.tx=f.ty=f.yaw=0;assert(dashboard::valid(f));p=dashboard::project(f,0,0,0,0);assert(p.x==360&&p.y==138);f.yaw=90;p=dashboard::project(f,0,12,0,0);assert(p.x>360&&p.y==138);
 std::puts("PASS bounded queue overflow/wrap, free/guided/reject/undo/reset/history and canonical dashboard projection");
}
