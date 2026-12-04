#include "continuity.hpp"
#include "pinnacle_fixture.hpp"
struct LossAfterScore:Fake{bool service(robot::auton::Sample& s)override{if(opens&&moves)return false;return Fake::service(s);}};
int main(){
 auto ss=stages();auto p=plan(ss);const auto before=robot::continuity::ledger.read(robot::continuity::Code::first_score,0).count;
 LossAfterScore lost;auto result=execute(p,lost);assert(!result&&lost.opens==1&&lost.finish_count==1);
 const auto retained=robot::continuity::ledger.read(robot::continuity::Code::first_score,lost.t);assert(retained.count==before+1&&!retained.active);
 assert(robot::continuity::ledger.read(robot::continuity::Code::second_cycle_abandoned,lost.t).count);
 // Required docking still fails on missing feedback; the existing explicitly optional dock falls back.

 // Existing baseline fixture explicitly exercises required/optional missing distance feedback.
 std::puts("PASS completed score retained after later service failure; cleanup stops remaining route without erasing score evidence");
}