#include "lifecycle_pros.hpp"
#include <cerrno>
namespace robot::lifecycle {
std::optional<mechanisms::DriverInput> ProsButtons::read(){
    errno=0;
    if(controller_.is_connected()!=1||errno)return std::nullopt;
    mechanisms::DriverInput out{};
    const auto read=[&](pros::controller_digital_e_t button,bool edge,bool& dest){
        errno=0;
        const auto value=edge?controller_.get_digital_new_press(button):controller_.get_digital(button);
        if(errno||(value!=0&&value!=1))return false;
        dest=value!=0;return true;
    };
    if(!read(pros::E_CONTROLLER_DIGITAL_L1,false,out.l1)||
       !read(pros::E_CONTROLLER_DIGITAL_L2,false,out.l2)||
       !read(pros::E_CONTROLLER_DIGITAL_DOWN,true,out.down_edge)||
       !read(pros::E_CONTROLLER_DIGITAL_R1,true,out.r1_edge)||
       !read(pros::E_CONTROLLER_DIGITAL_B,false,out.b)||
       !read(pros::E_CONTROLLER_DIGITAL_X,false,out.x))return std::nullopt;
    return out;
}
}
