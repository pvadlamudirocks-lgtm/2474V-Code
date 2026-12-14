#include "rapid_calibration.hpp"
#include "telemetry_queue.hpp"
#include "drive_diagnostics.hpp"
namespace rapid {
namespace {struct Ui{unsigned session=0,sequence=0;int action=0;unsigned padding=0;};robot::diagnostics::Mailbox<Ui> ui;}
void post_ui_action(unsigned session,int action){if(!session||action<1||action>6)return;static unsigned sequence=0;ui.publish({session,++sequence,action,0});}
int take_ui_action(unsigned session){Ui value;static unsigned seen=0;if(!ui.read(value)||value.sequence==seen)return 0;seen=value.sequence;return value.session==session?value.action:0;}
Workflow& workflow(){static Workflow state;return state;}
void command(int action){auto& w=workflow();
 if(action==1){w.guided=true;w.reset();}if(action==2){w.guided=false;w.reset();}
 if(action==3||(action==4&&!w.rejected)){const unsigned id=w.undo();telemetry::printf("RAPID_UNDO trial=%u id=%u\n",w.trial,id);}if(action==4)w.rejected=false;
 if(action==5)w.reset();
 if(action==6)for(unsigned i=w.history_count>16?w.history_count-16:0;i<w.history_count;++i){const auto& c=w.history[i];telemetry::printf("RAPID_REVIEW trial=%u id=%u x=%.4f y=%.4f h=%.3f lift=%.3f\n",w.trial,c.id,c.pose.x,c.pose.y,c.pose.heading,c.lift);}
 if(action==1||action==2||action==5)telemetry::printf("RAPID_RESET trial=%u guided=%d\n",w.trial,w.guided);
 telemetry::printf("RAPID_PROMPT trial=%u step=%u instruction=%s\n",w.trial,w.step,w.instruction());
}
void capture(Capture c){auto& w=workflow();const unsigned step=w.step;const char* name=w.name();const char* error=w.accept(c);
 telemetry::printf("RAPID_CAPTURE trial=%u id=%u ms=%u step=%u name=%s accepted=%d reason=%s x=%.4f y=%.4f h=%.3f lift=%.3f claw_command=%d claw_observed=unknown observation=human_event_marker stationary=%d\n",w.trial,c.id,c.ms,step,name,!error,error?error:"accepted",c.pose.x,c.pose.y,c.pose.heading,c.lift,c.claw,c.stationary);
 telemetry::printf("RAPID_PROMPT trial=%u step=%u instruction=%s\n",w.trial,w.step,w.instruction());
}
}
