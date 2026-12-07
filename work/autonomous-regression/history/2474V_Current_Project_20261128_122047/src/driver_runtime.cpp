#include "robot_runtime.hpp"
#include "chassis.hpp"
#include "driver_control.hpp"
#include "driver_heading_hold.hpp"
#include <cmath>
#include <cerrno>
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
void run_driver(){
    if(!begin_driver())return;
    DirectDrivePolicy policy;commissioning::HeadingHold heading;
    bool previous_r1=false,previous_down=false;
    while(!pros::competition::is_disabled()&&!pros::competition::is_autonomous()){
        const auto now=pros::millis();driver_heartbeat();
        if(!sensors_healthy())break;
        DriveInput input{};input.allowed=true;
        errno=0;const int connected=hw::controller.is_connected();bool ok=!errno&&(connected==1||connected==2);
        bool a=false,up=false;ok=ok&&button(pros::E_CONTROLLER_DIGITAL_A,a);
        errno=0;input.forward=hw::controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);ok=ok&&!errno&&std::abs(input.forward)<=127;
        errno=0;input.turn=hw::controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);ok=ok&&!errno&&std::abs(input.turn)<=127;
        errno=0;const int up_edge=hw::controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP);ok=ok&&!errno&&(up_edge==0||up_edge==1);up=up_edge==1;
        bool l1=false,l2=false,r1=false,down=false,b=false,x=false,y=false;
        ok=ok&&button(pros::E_CONTROLLER_DIGITAL_L1,l1)&&button(pros::E_CONTROLLER_DIGITAL_L2,l2)&&button(pros::E_CONTROLLER_DIGITAL_R1,r1)&&button(pros::E_CONTROLLER_DIGITAL_DOWN,down)&&button(pros::E_CONTROLLER_DIGITAL_B,b)&&button(pros::E_CONTROLLER_DIGITAL_X,x)&&button(pros::E_CONTROLLER_DIGITAL_Y,y);
        input.valid=ok;input.held=a;
        legacy::Feedback fb{};fb.sampled_ms=pros::millis();
        errno=0;const auto l=hw::left.get_position(0);const int le=errno;
        errno=0;const auto r=hw::right.get_position(0);const int re=errno;
        fb.left={l,legacy::Units::rotations,true};fb.right={r,legacy::Units::rotations,true};fb.valid=!le&&!re&&std::isfinite(l)&&std::isfinite(r);
        auto base=policy.step(input,up,fb,pros::millis());if(!base)break;
        const auto output=heading.apply(input,*base,chassis.getPose().theta,now);
        if(!driver_output(output,policy.coast()))break;
        const bool allow=ok&&!a&&output.active;
        const mechanisms::DriverInput buttons{l1,l2,down&&!previous_down,r1&&!previous_r1,b,x};
        if(!driver_mechanisms(buttons,allow,!l1&&!l2&&!down&&!r1&&!b&&!x))break;
        previous_r1=allow?r1:false;previous_down=allow?down:false;
        pros::delay(10);
    }
    disable_robot();
}
}
