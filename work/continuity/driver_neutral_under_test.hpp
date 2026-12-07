bool button(pros::controller_digital_e_t key,bool& value){errno=0;const int v=hw::controller.get_digital(key);if(errno||(v!=0&&v!=1))return false;value=v==1;return true;}
namespace robot {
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
}
