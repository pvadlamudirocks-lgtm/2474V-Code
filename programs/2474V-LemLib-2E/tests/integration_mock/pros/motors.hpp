#pragma once
#include <cstdint>
namespace pros {
namespace v5 {enum class MotorGears{green,blue};enum class MotorBrake{brake};}
inline int motor_constructions=0;
struct Motor{explicit Motor(int p,v5::MotorGears g=v5::MotorGears::green):port(p),gear(g){++motor_constructions;} int port;v5::MotorGears gear=v5::MotorGears::green;int last=0,zeros=0;bool velocity=false,fail=false,brake=false;
 int get_port()const{return port;}v5::MotorGears get_gearing()const{return gear;}
 int move(int c){last=c;velocity=false;return fail?2147483647:1;}
 int move_velocity(int c){last=c;velocity=true;return fail?2147483647:1;}
 int move_voltage(int c){last=c;velocity=false;if(!c)++zeros;return fail?2147483647:1;}
 int set_brake_mode(v5::MotorBrake){brake=true;return fail?2147483647:1;}
};}
