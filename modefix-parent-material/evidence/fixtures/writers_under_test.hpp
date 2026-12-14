std::int32_t DriveMotors::move(std::int32_t command)const{
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return PROS_ERR;}
    if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return PROS_ERR;}
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    // Only the explicitly selected supervised fault-2 option has a hardware envelope.
    if(low_power&&(command < -30||command > 30)){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move(command);
    for(int p:this==&hw::right?std::array<int,2>{-3,2}:std::array<int,2>{-6,4})robot::motor_health::command(p,(p<0?-1:1)*command*12000/127,1,pros::millis(),result==1&&!errno);
    (this==&hw::right?right_command:left_command)=command;
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    return result;
}
std::int32_t DriveMotors::move_voltage(std::int32_t mv)const{
    Lock lock(output_mutex);if(!lock){lock_timeout("output_mutex");return PROS_ERR;}
    if(robot::motor_health::drive_fault_active()){owner=Owner::none;faulted=true;reason="motor protective fault";raw_zero();return PROS_ERR;}
    if(owner!=Owner::autonomous||!auton_mode()||faulted||!emergency_clear()||low_power_expired())return PROS_ERR;
    if(low_power&&(mv < -2834||mv > 2834)){owner=Owner::none;reason="low-power envelope exceeded";raw_zero();return PROS_ERR;}
    const int result=pros::MotorGroup::move_voltage(mv);
    for(int p:this==&hw::right?std::array<int,2>{-3,2}:std::array<int,2>{-6,4})robot::motor_health::command(p,(p<0?-1:1)*mv,1,pros::millis(),result==1&&!errno);
    if(result!=1){owner=Owner::none;faulted=true;reason="drive write";raw_zero();}
    else (this==&hw::right?right_command:left_command)=static_cast<int>(std::lround(mv*127.0/12000.0));
    return result;
}
