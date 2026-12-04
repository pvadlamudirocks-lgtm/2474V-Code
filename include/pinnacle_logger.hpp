#pragma once
#include "pinnacle_offline.hpp"
#include "pinnacle_menu.hpp"
namespace robot::pinnacle {
Range readRange(int index);
void calibrationTick(unsigned session,unsigned now,bool mark,int control,Pose,double lift,int commanded_claw,double commanded_lift=unknown);
void calibrationEnd();
Mode calibrationMode();
bool rawDiagnostics();
const char* calibrationInstruction();
unsigned calibrationStep();
unsigned calibrationLatestId();
double calibrationLatestLift();
const char* calibrationRejection();
void shadowTick(unsigned now,Pose pose,double lift,bool stationary);
void calibrationMenu(const MenuCommand&,bool standalone_calibration);
}
