#pragma once
#include <array>
#include <cerrno>
#include <cstdint>
#include <vector>
#include "pros/misc.hpp"
namespace pros {
inline int group_constructions=0;
enum class MotorUnits {counts, rotations, degrees, invalid};
enum class MotorGears {blue, green, invalid};
enum class MotorBrake {brake, coast};
namespace v5 {using MotorGears=::pros::MotorGears;}
class MotorGroup {
public:
 explicit MotorGroup(std::array<std::int8_t,2> p, MotorGears = MotorGears::blue): ports(p) {++group_constructions;}
 std::array<std::int8_t,2> ports;
 std::array<double,2> positions{0,0};
 std::array<MotorUnits,2> units{MotorUnits::counts,MotorUnits::counts};
 std::array<MotorGears,2> gears{MotorGears::blue,MotorGears::blue};
 mutable std::vector<int> writes;
 mutable std::vector<MotorBrake> brakes;
 bool fail_nonzero=false, fail_zero=false, disable_after_write=false, fail_read=false;
 std::int8_t size() const{return 2;}
 std::int8_t get_port(std::uint8_t i=0)const{return ports[i];}
 MotorGears get_gearing(std::uint8_t i=0)const{return gears[i];}
 MotorUnits get_encoder_units(std::uint8_t i=0)const{return units[i];}
 double get_position(std::uint8_t i=0)const{if(fail_read){errno=EIO;return 0;}return positions[i];}
 int set_encoder_units_all(MotorUnits u){units.fill(u);return 1;}
 int set_gearing_all(MotorGears g){gears.fill(g);return 1;}
 int tare_position_all(){positions.fill(0);return 1;}
 int set_brake_mode_all(MotorBrake b)const{brakes.push_back(b);return 1;}
 int move(int cmd)const{return move_voltage(cmd);}
 int move_voltage(int mv)const{writes.push_back(mv);if(mv&&disable_after_write)competition::disabled=true;if((mv&&fail_nonzero)||(!mv&&fail_zero)){errno=EIO;return 2147483647;}return 1;}
};
}
