#pragma once
namespace lemlib {
enum class AngularDirection{CW_CLOCKWISE,CCW_COUNTERCLOCKWISE,AUTO};
enum class DriveSide{LEFT,RIGHT};
struct MoveToPointParams{bool forwards=true;float maxSpeed=127,minSpeed=0,earlyExitRange=0;};
struct MoveToPoseParams{bool forwards=true;float horizontalDrift=0,lead=.6F,maxSpeed=127,minSpeed=0,earlyExitRange=0;};
struct TurnToHeadingParams{AngularDirection direction=AngularDirection::AUTO;int maxSpeed=127,minSpeed=0;float earlyExitRange=0;};
struct SwingToHeadingParams{AngularDirection direction=AngularDirection::AUTO;float maxSpeed=127,minSpeed=0,earlyExitRange=0;};
struct Chassis{int calls=0;void moveToPoint(float,float,int,MoveToPointParams,bool){++calls;}void moveToPose(float,float,float,int,MoveToPoseParams,bool){++calls;}void turnToHeading(float,int,TurnToHeadingParams,bool){++calls;}void swingToHeading(float,DriveSide,int,SwingToHeadingParams,bool){++calls;}};
}
