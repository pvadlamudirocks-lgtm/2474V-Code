#pragma once
#include "native_output_guard.hpp"
namespace lemlib {
enum class AngularDirection{CW_CLOCKWISE,CCW_COUNTERCLOCKWISE,AUTO};enum class DriveSide{LEFT,RIGHT};
struct MoveToPointParams{bool forwards=true;float maxSpeed=127,minSpeed=0,earlyExitRange=0;};
struct MoveToPoseParams{bool forwards=true;float horizontalDrift=0,lead=.6F,maxSpeed=127,minSpeed=0,earlyExitRange=0;};
struct TurnToHeadingParams{AngularDirection direction=AngularDirection::AUTO;int maxSpeed=127,minSpeed=0;float earlyExitRange=0;};
struct SwingToHeadingParams{AngularDirection direction=AngularDirection::AUTO;float maxSpeed=127,minSpeed=0,earlyExitRange=0;};
struct Chassis{int calls=0;
 void mock(robot::navigation::Kind k,int t,float max,bool async){++calls;auto* g=robot::navigation::active_native_output();if(!g)return;if(g->enter(k,max,t,async))g->pair(80,-40);g->finish();}
 void moveToPoint(float,float,int t,MoveToPointParams p,bool a){mock(robot::navigation::Kind::point,t,p.maxSpeed,a);}
 void moveToPose(float,float,float,int t,MoveToPoseParams p,bool a){mock(robot::navigation::Kind::pose,t,p.maxSpeed,a);}
 void turnToHeading(float,int t,TurnToHeadingParams p,bool a){mock(robot::navigation::Kind::turn,t,p.maxSpeed,a);}
 void swingToHeading(float,DriveSide,int,SwingToHeadingParams,bool){++calls;}
};}
