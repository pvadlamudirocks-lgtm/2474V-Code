#pragma once
#include "pinnacle_offline.hpp"
#include "pinnacle_menu.hpp"
namespace robot::pinnacle {
Range readRange(int index);
void calibrationTick(unsigned session,unsigned now,bool mark,int control,Pose,double lift,int commanded_claw,double commanded_lift=unknown);
void calibrationEnd();
Mode calibrationMode();
void calibrationMenu(const MenuCommand&,bool standalone_calibration);
}
