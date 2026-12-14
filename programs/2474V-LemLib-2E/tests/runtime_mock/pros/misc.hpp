#pragma once
#include <array>
#include <cstdint>
#include <cerrno>
namespace pros {
enum {E_CONTROLLER_ANALOG_LEFT_Y,E_CONTROLLER_ANALOG_RIGHT_X};
enum controller_digital_e_t {E_CONTROLLER_DIGITAL_UP,E_CONTROLLER_DIGITAL_L1,E_CONTROLLER_DIGITAL_L2,E_CONTROLLER_DIGITAL_DOWN,E_CONTROLLER_DIGITAL_R1,E_CONTROLLER_DIGITAL_B,E_CONTROLLER_DIGITAL_X,E_CONTROLLER_DIGITAL_A,E_CONTROLLER_DIGITAL_Y};
enum {E_CONTROLLER_MASTER};
inline int controller_constructions=0;
namespace competition {inline std::uint8_t disabled=1,autonomous=0;inline std::uint8_t is_disabled(){return disabled;}inline std::uint8_t is_autonomous(){return autonomous;}}
class Controller {
public:
 explicit Controller(int=0){++controller_constructions;}
 int connected=1,y=0,x=0;std::array<int,9> buttons{},edges{};bool fail=false;
 int is_connected(){return connected;}
 int get_analog(int c){return c==E_CONTROLLER_ANALOG_LEFT_Y?y:x;}
 int get_digital(controller_digital_e_t c){if(fail)errno=EIO;return buttons[c];}
 int get_digital_new_press(controller_digital_e_t c){if(fail)errno=EIO;int v=edges[c];edges[c]=0;return v;}
};
}
