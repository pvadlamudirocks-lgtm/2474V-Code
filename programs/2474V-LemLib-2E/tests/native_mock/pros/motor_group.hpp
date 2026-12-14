#pragma once
namespace pros {struct MotorGroup{int writes=0;int move_voltage(int){++writes;return 1;}};}
