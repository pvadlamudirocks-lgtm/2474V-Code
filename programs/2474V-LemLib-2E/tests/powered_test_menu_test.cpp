#include "powered_test_menu.hpp"
#include <cstdio>
#include <cstdlib>
using namespace robot::test_menu;
unsigned checks=0;
#define CHECK(x) do{++checks;if(!(x)){std::printf("FAIL %d: %s\n",__LINE__,#x);std::abort();}}while(0)
Command parse(Parser& p,const char* s,bool allowed=true){Command last;for(;*s;++s){auto c=p.feed(*s,allowed);if(c.action!=Action::none)last=c;}return last;}
int main(){
 Mode standalone{false,false,false,false,false},disabled{true,true,false,true,true},run{true,true,false,true,false},field{true,false,true,true,false};
 CHECK(maySelect(standalone)&&maySelect(disabled)&&!maySelect(run)&&!maySelect(field));
 CHECK(mayRun(run)&&!mayRun(disabled)&&!mayRun(field)&&!mayRun(standalone));
 Parser p;CHECK(parse(p,":test=menu\n").action==Action::help);CHECK(parse(p,":test=cancel\n").action==Action::cancel);
 for(unsigned i=1;i<unsigned(Test::count);++i){char input[64];std::snprintf(input,sizeof(input),":test=%s\r\n",name(Test(i)));auto c=parse(p,input);CHECK(c.action==Action::select&&c.test==Test(i));}
 CHECK(parse(p,":test=forward24junk\n").action==Action::invalid);CHECK(parse(p,":test=none\n").action==Action::invalid);
 CHECK(parse(p,":test=aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\n").action==Action::invalid);
 CHECK(parse(p,":test=forward24\n",false).action==Action::none);parse(p,":test=forward");p.feed('2',false);CHECK(parse(p,"4\n").action==Action::none);
 Selection s;CHECK(s.take(1000,run)==Test::none);CHECK(!s.arm(Test::forward24,1000,field));CHECK(!s.arm(Test::none,1000,standalone));
 CHECK(s.arm(Test::forward24,1000,disabled));CHECK(s.pending(2000)==Test::forward24);CHECK(s.take(2000,run)==Test::forward24);CHECK(s.take(2001,run)==Test::none);
 CHECK(s.arm(Test::cw90,1000,standalone));CHECK(s.take(2000,field)==Test::none);CHECK(s.take(3000,run)==Test::none);
 CHECK(s.arm(Test::cw90,1000,standalone));CHECK(s.pending(302000)==Test::none);CHECK(s.take(302001,run)==Test::none);
 CHECK(s.arm(Test::cw90,1000,standalone));s.clear();CHECK(s.take(2000,run)==Test::none);
 CHECK(s.arm(Test::cw90,0xfffffff0u,standalone));CHECK(s.take(100,run)==Test::none); // conservative timer wrap
 CHECK(!validSegment(segment_trial));SegmentTrial a;a.configured=a.reference_qualified=true;a.start={0,0,0};a.target={0,10,0};a.timeout=1500;a.max_speed=40;
 CHECK(validSegment(a));a.max_speed=61;CHECK(!validSegment(a));a.max_speed=40;a.lead=1.1f;CHECK(!validSegment(a));a.lead=.6f;a.reference_qualified=false;CHECK(!validSegment(a));a.reference_qualified=true;
 a.kind=SegmentKind::heading;CHECK(!validSegment(a));a.target={0,0,90};CHECK(validSegment(a));a.reverse=true;CHECK(!validSegment(a));
 std::printf("PASS powered menu checks=%u; no hardware\n",checks);
}
