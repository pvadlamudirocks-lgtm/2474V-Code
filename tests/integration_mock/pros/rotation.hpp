#pragma once
#include <cstdint>
namespace pros {inline int rotation_constructions=0;struct Rotation{explicit Rotation(int p=16):port(p){++rotation_constructions;} int port=16,raw=0,resets=0;bool reverse=true;
 int get_port()const{return port;}int set_reversed(bool b){reverse=b;return 1;}int get_reversed()const{return reverse;}int reset_position(){raw=0;++resets;return 1;}int get_position()const{return raw;}
};}
