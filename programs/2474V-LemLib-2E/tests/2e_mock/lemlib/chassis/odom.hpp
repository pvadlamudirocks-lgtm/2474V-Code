#pragma once
#include "trackingWheel.hpp"
#include "pros/imu.hpp"
namespace lemlib {struct Drivetrain{Drivetrain(pros::MotorGroup*,pros::MotorGroup*,float,float,float,float){}};struct OdomSensors{TrackingWheel *a,*b,*c,*d;pros::Imu* i;};struct Pose{float x,y,theta;Pose(float x,float y,float t):x(x),y(y),theta(t){}};inline Pose pose(0,0,0);inline void setSensors(OdomSensors,Drivetrain){}inline void update(){}inline void setPose(Pose p){pose=p;}inline Pose getPose(){return pose;}}
