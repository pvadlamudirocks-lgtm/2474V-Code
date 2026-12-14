#pragma once
namespace robot::odometry_requirements {
template<class Sensors,class Wheel> bool uses(const Sensors& s,const Wheel* wheel){
    return s.vertical1==wheel||s.vertical2==wheel||s.horizontal1==wheel||s.horizontal2==wheel;
}
}
