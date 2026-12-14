#pragma once
#include <cstdint>
namespace pros {
enum { E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X, E_CONTROLLER_DIGITAL_UP };
namespace competition { inline bool disabled=false, autonomous=false; inline bool is_disabled(){return disabled;} inline bool is_autonomous(){return autonomous;} }
class Controller {
public:
 int connected=1, y=0, x=0, up=0;
 int is_connected(){return connected;}
 int get_analog(int channel){return channel==E_CONTROLLER_ANALOG_LEFT_Y?y:x;}
 int get_digital_new_press(int){return up;}
};
}
