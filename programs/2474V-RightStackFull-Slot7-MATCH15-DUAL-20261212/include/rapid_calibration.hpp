#pragma once
#include "pinnacle_offline.hpp"
#include <array>
namespace rapid {
inline constexpr unsigned pose_interval_ms=100,detail_interval_ms=1000;
using robot::pinnacle::Pose;
struct Step{const char* name;const char* instruction;bool moving;};
inline constexpr Step steps[]{
 {"preload_clearance","Set safe preload clearance lift; stop",false},{"preload_score_lift","Set preload scoring lift; stop",false},
 {"preload_score_pose","Mark physically successful preload scoring pose",false},{"goal_base","Mark gentle or measured zero-gap reference",false},
 {"goal_retreat","Reverse to post-score clearance; stop",false},{"safe_lower","Mark location safe to lower lift",false},{"safe_turn","Mark location safe to turn",false},
 {"loader_collection","Mark actual Match Loader collection pose",false},{"stack_extraction","Mark safe stack extraction pose",false},
 {"stack_clearance","Set safe stack clearance lift",false},{"stack_score_lift","Set stack scoring lift",false},
 {"unloaded_raise_start","Mark unloaded raise START",true},{"unloaded_raise_end","Mark observed unloaded raise COMPLETE",true},
 {"unloaded_lower_start","Mark unloaded lower START",true},{"unloaded_lower_end","Mark observed unloaded lower COMPLETE",true},
 {"loaded_raise_start","Mark loaded raise START",true},{"loaded_raise_end","Mark observed loaded raise COMPLETE",true},
 {"loaded_lower_start","Mark loaded lower START",true},{"loaded_lower_end","Mark observed loaded lower COMPLETE",true},
 {"claw_open_start","Mark claw OPEN command",true},{"claw_open_end","Mark human-observed OPEN completion",true},
 {"claw_close_start","Mark claw CLOSE command",true},{"claw_close_end","Mark human-observed CLOSE completion",true},
 {"driver_lower_preset","Mark desired driver lower preset lift; stop",false},{"distance_optional","Optional distance pose; legacy mode16 for range trials",false}};
struct Capture{unsigned id=0,ms=0;Pose pose{};double lift=0;int claw=-1;bool valid=false,stationary=false;};
struct Workflow{
 bool guided=false,rejected=false,mark_seen=false;const char* rejection="";unsigned step=0,trial=1,history_count=0,last_mark=0;std::array<Capture,25> accepted{};std::array<Capture,64> history{};Capture latest{};
 const char* instruction()const{return !guided?"FREE: R2/Space marks; :guided starts sequence":step<25?steps[step].instruction:"COMPLETE: :review or :reset";}
 const char* name()const{return guided&&step<25?steps[step].name:"free";}
 const char* accept(Capture c){rejected=true;if(!c.valid||!robot::pinnacle::finite(c.pose)||!std::isfinite(c.lift))return rejection="invalid odometry/raw/motor feedback";if(guided&&step>=25)return rejection="guided sequence complete";if(mark_seen&&c.ms-last_mark<80)return rejection="capture debounce; retry after 80ms";if(guided&&!steps[step].moving&&!c.stationary)return rejection="requires stationary drive window";if(guided)accepted[step++]=c;if(history_count==history.size()){for(unsigned i=1;i<history_count;++i)history[i-1]=history[i];--history_count;}history[history_count++]=latest=c;rejected=false;rejection="";mark_seen=true;last_mark=c.ms;return nullptr;}
 unsigned undo(){rejected=false;rejection="";mark_seen=false;if(guided&&step)--step;if(!history_count)return 0;const unsigned id=history[--history_count].id;latest=history_count?history[history_count-1]:Capture{};return id;}
 void reset(){step=0;++trial;accepted={};history_count=0;latest={};rejected=false;mark_seen=false;rejection="";}
};
Workflow& workflow();
void command(int action);
void capture(Capture);
void post_ui_action(unsigned session,int action);
int take_ui_action(unsigned session);
}
