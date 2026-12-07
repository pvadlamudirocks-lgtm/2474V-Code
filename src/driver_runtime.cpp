#include "continuity.hpp"
#include "telemetry_queue.hpp"
#include "robot_runtime.hpp"
#include "chassis.hpp"
#include "driver_control.hpp"
#include "driver_heading_hold.hpp"
#include <cmath>
#include <cerrno>
#include <cstdio>
#include <cstring>
namespace robot {
namespace {
using commissioning::DriveInput;using commissioning::DriveOutput;
namespace legacy=driver;
class DirectDrivePolicy {
public:
    std::optional<DriveOutput> step(DriveInput in, bool up_edge, legacy::Feedback fb, std::uint32_t now) {
        if(!in.valid||!in.allowed||in.held||in.forward< -127||in.forward>127||in.turn< -127||in.turn>127){reset();return DriveOutput{};}
        const bool neutral=std::abs(in.forward)<=5&&std::abs(in.turn)<=5;
        if(!ready_){
            if(!neutral)return DriveOutput{};
            // Explicit commissioning of the nominal blue-count conversion, not
            // a claim that the old firmware's actual encoder scale was measured.
            if(!control_.begin(fb,now,true))return std::nullopt;
            ready_=true;
        }
        const auto cmd=control_.step({in.forward,in.turn,up_edge},fb,now);
        if(!cmd)return std::nullopt;
        return DriveOutput{legacy::command_to_mv(cmd->left),legacy::command_to_mv(cmd->right),true};
    }
    bool rebase(legacy::Feedback fb,std::uint32_t now){
        const bool was_coast=coast();
        if(!control_.begin(fb,now,true))return false;
        ready_=true;
        if(was_coast&&!control_.step({0,0,true},fb,now))return false;
        return true;
    }
    bool coast() const{return ready_&&control_.brake()==legacy::Brake::coast;}
    void reset(){ready_=false;control_=legacy::Control{};}
private:
    bool ready_=false;
    legacy::Control control_{};
};

bool button(pros::controller_digital_e_t key,bool& value){errno=0;const int v=hw::controller.get_digital(key);if(errno||(v!=0&&v!=1))return false;value=v==1;return true;}
}
// Same neutral requirement at entry and automatic current-health recovery.
bool health_recovery_neutral(){
    errno=0;const int connected=hw::controller.is_connected();if(errno||(connected!=1&&connected!=2))return false;
    errno=0;const int y=hw::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);if(errno||y< -5||y>5)return false;
    errno=0;const int x=hw::controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);if(errno||x< -5||x>5)return false;
    for(auto key:{pros::E_CONTROLLER_DIGITAL_A,pros::E_CONTROLLER_DIGITAL_L1,pros::E_CONTROLLER_DIGITAL_L2,
                  pros::E_CONTROLLER_DIGITAL_R1,pros::E_CONTROLLER_DIGITAL_DOWN,pros::E_CONTROLLER_DIGITAL_B,pros::E_CONTROLLER_DIGITAL_X}){
        bool held=false;if(!button(key,held)||held)return false;
    }
    return true;
}
void run_driver(){
    telemetry::printf("LEMLIB MATCH CONTINUITY V9: Vedant arcade; heading hold OFF; brake kp=2; sustained stall guard; neutral recovery\n");
    if(!begin_driver()){
        while(driver_recovery_pending()&&!pros::competition::is_disabled()&&!pros::competition::is_autonomous()){
            driver_heartbeat();
            if(health_recovery_neutral()&&begin_driver())break;
            pros::delay(100);
        }
        if(std::strcmp(stop_reason(),"driver")!=0)return;
    }
    DirectDrivePolicy policy;commissioning::HeadingHold heading;
    bool previous_r1=false,previous_down=false;
    bool arcade_fallback=!driver_feedback_available(), armed=false, mechanisms_available=driver_mechanisms_available(), odom_failed=false;
    unsigned last_recovery_attempt=0,last_mechanism_retry=0;
    bool waiting_recovery=false;
    bool stationary_armed=false;
    unsigned last_driver_trace=0;
    while(!pros::competition::is_disabled()&&!pros::competition::is_autonomous()){
        const auto now=pros::millis();driver_heartbeat();
        if(waiting_recovery){
            // Stay in the driver period. No powered output while faulted;
            // do not consume a finite retry budget or resume a held command.
            if(!driver_recovery_pending())break;
            if(now-last_recovery_attempt>=100u&&health_recovery_neutral()){
                last_recovery_attempt=now;
                if(recover_driver_output()){
                    waiting_recovery=false;armed=false;policy.reset();heading.reset();
                    previous_r1=previous_down=false;
                    mechanisms_available=driver_mechanisms_available();
                }
            }
            if(waiting_recovery&&driver_health_recovery_pending()){
                bool a=false,l1=false,l2=false,r1=false,down=false,b=false,x=false;
                errno=0;const int c=hw::controller.is_connected();
                bool ok=!errno&&(c==1||c==2)&&button(pros::E_CONTROLLER_DIGITAL_A,a)&&button(pros::E_CONTROLLER_DIGITAL_L1,l1)&&button(pros::E_CONTROLLER_DIGITAL_L2,l2)&&button(pros::E_CONTROLLER_DIGITAL_R1,r1)&&button(pros::E_CONTROLLER_DIGITAL_DOWN,down)&&button(pros::E_CONTROLLER_DIGITAL_B,b)&&button(pros::E_CONTROLLER_DIGITAL_X,x);
                const bool neutral=!l1&&!l2&&!r1&&!down&&!b&&!x;
                if(!ok||a)stationary_armed=false;else if(neutral)stationary_armed=true;
                const bool allowed=ok&&!a&&stationary_armed;
                const bool serviced=stationary_mechanism_tick({l1,l2,down&&!previous_down,r1&&!previous_r1,b,x},allowed,neutral);
                previous_r1=serviced&&allowed?r1:false;previous_down=serviced&&allowed?down:false;
                if(!serviced)stationary_armed=false;
            }
            pros::delay(10);continue;
        }
        // A recovered sensor can still leave an invalid integrated pose. Do not
        // re-enable heading hold mid-period on the strength of one valid sample.
        if(!odom_failed&&!sensors_healthy()){
            odom_failed=true;heading.reset();continuity::ledger.note(continuity::Code::localization,now,continuity::Effect::degraded);
            telemetry::printf("DRIVER WARNING: localization invalid; heading assist off for this driver period\n");
        }
        DriveInput input{};input.allowed=true;
        errno=0;const int connected=hw::controller.is_connected();bool ok=!errno&&(connected==1||connected==2);
        bool a=false,up=false;ok=ok&&button(pros::E_CONTROLLER_DIGITAL_A,a);
        errno=0;input.forward=hw::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);ok=ok&&!errno&&input.forward>=-127&&input.forward<=127;
        errno=0;input.turn=hw::controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);ok=ok&&!errno&&input.turn>=-127&&input.turn<=127;
        errno=0;const int up_edge=hw::controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP);up=!errno&&up_edge==1;
        bool l1=false,l2=false,r1=false,down=false,b=false,x=false;
        const bool mechanism_input_ok=button(pros::E_CONTROLLER_DIGITAL_L1,l1)&&button(pros::E_CONTROLLER_DIGITAL_L2,l2)&&button(pros::E_CONTROLLER_DIGITAL_R1,r1)&&button(pros::E_CONTROLLER_DIGITAL_DOWN,down)&&button(pros::E_CONTROLLER_DIGITAL_B,b)&&button(pros::E_CONTROLLER_DIGITAL_X,x);
        input.valid=ok;input.held=a;
        legacy::Feedback fb{};fb.sampled_ms=pros::millis();
        errno=0;const auto l=hw::left.get_position(0);const int le=errno;
        errno=0;const auto r=hw::right.get_position(0);const int re=errno;
        fb.left={l,legacy::Units::rotations,true};fb.right={r,legacy::Units::rotations,true};fb.valid=driver_feedback_available()&&!le&&!re&&std::isfinite(l)&&std::isfinite(r);
        // Keep the existing neutral rearm on startup, controller loss or A.
        static bool controller_bad=false;
        if(!ok&&!controller_bad)continuity::ledger.note(continuity::Code::controller,now,continuity::Effect::local);
        controller_bad=!ok;
        if(ok)continuity::ledger.resolve(continuity::Code::controller,now);
        if(!ok||a)armed=false;
        else if(std::abs(input.forward)<=5&&std::abs(input.turn)<=5)armed=true;
        const auto feedback_now=pros::millis();
        if(!arcade_fallback&&!legacy::normalize(fb,feedback_now)){
            arcade_fallback=true;policy.reset();heading.reset();continuity::ledger.note(continuity::Code::encoder,now,continuity::Effect::degraded);
            telemetry::printf("DRIVER WARNING: encoder feedback; direct arcade, no position hold for this driver period\n");
        }
        std::optional<DriveOutput> base;
        if(!arcade_fallback){
            base=policy.step(input,up,fb,feedback_now);
            if(!base){arcade_fallback=true;policy.reset();heading.reset();continuity::ledger.note(continuity::Code::encoder,now,continuity::Effect::degraded);telemetry::printf("DRIVER WARNING: feedback controller failed; direct arcade fallback\n");}
        }
        if(arcade_fallback){
            base=DriveOutput{};
            if(armed&&ok&&!a){
                const auto cmd=legacy::arcade_mix(input.forward,input.turn);
                if(cmd)base=DriveOutput{legacy::command_to_mv(cmd->left),legacy::command_to_mv(cmd->right),true};
            }
        }
        DriveOutput output=*base;
        if(commissioning::HeadingHold::enabled&&!odom_failed&&!arcade_fallback)output=heading.apply(input,output,chassis.getPose().theta,now);
        else heading.reset();
        if(driver_telemetry_paused()){
            armed=false;policy.reset();heading.reset();previous_r1=previous_down=false;
            resume_driver_telemetry(ok&&!a&&mechanism_input_ok&&std::abs(input.forward)<=5&&std::abs(input.turn)<=5&&!l1&&!l2&&!r1&&!down&&!b&&!x);
            output={}; // release is followed by the existing policy's neutral rebase
        }
        if(!driver_output(output,!arcade_fallback&&policy.coast())){
            stop_mechanisms(); // do not leave a previously powered mechanism running during recovery
            armed=false;policy.reset();heading.reset();previous_r1=previous_down=false;
            if(!driver_recovery_pending())break;
            waiting_recovery=true;stationary_armed=false;last_recovery_attempt=now;
            telemetry::printf("DRIVER HOLD: %s; neutral + verified fresh health for recovery\n",stop_reason());
            pros::delay(10);continue;
        }
        // Observational only. Log accepted logical group voltages and raw inputs together.
        if(now-last_driver_trace>=100u){
            last_driver_trace=now;
            const auto mixed=legacy::arcade_mix(input.forward,input.turn);
            telemetry::printf("DRV ms=%u y=%d x=%d mix=%d,%d mv=%d,%d active=%d armed=%d hh=%d corr=%d coast=%d fallback=%d\n",
                (unsigned)now,input.forward,input.turn,mixed?mixed->left:0,mixed?mixed->right:0,
                output.active?output.left:0,output.active?output.right:0,int(output.active),int(armed),
                int(heading.engaged()),heading.correction(),int(!arcade_fallback&&policy.coast()),int(arcade_fallback));
        }
        const bool allow=ok&&!a&&armed&&!driver_telemetry_paused()&&mechanism_input_ok;
        const mechanisms::DriverInput buttons{l1,l2,down&&!previous_down,r1&&!previous_r1,b,x};
        if(mechanisms_available&&!driver_mechanisms(buttons,allow,!l1&&!l2&&!down&&!r1&&!b&&!x)){
            // The mechanism session is quarantined; do not keep retrying a failed lift.
            mechanisms_available=false;
            if(!quarantine_driver_mechanisms()){telemetry::printf("DRIVER HOLD: mechanism zero write failed\n");waiting_recovery=true;last_recovery_attempt=now;armed=false;policy.reset();heading.reset();pros::delay(10);continue;}
            telemetry::printf("DRIVER WARNING: mechanism fault; lift/toggle stopped; drivetrain remains available\n");
        }
        if(!mechanisms_available&&allow&&!l1&&!l2&&!down&&!r1&&!b&&!x&&now-last_mechanism_retry>=250u){
            last_mechanism_retry=now;
            mechanisms_available=retry_driver_mechanisms();
        }
        if(!mechanisms_available&&!driver_isolated_toggle(buttons,allow)){telemetry::printf("DRIVER HOLD: isolated mechanism zero unconfirmed\n");waiting_recovery=true;last_recovery_attempt=now;armed=false;policy.reset();heading.reset();pros::delay(10);continue;}
        previous_r1=allow?r1:false;previous_down=allow?down:false;
        pros::delay(10);
    }
    disable_robot();
}
}
