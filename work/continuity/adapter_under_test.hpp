bool installed(int port,pros::c::v5_device_e_t expected){errno=0;const auto type=pros::c::get_plugged_type(static_cast<std::uint8_t>(port));if(errno)health_read_error=true;return errno==0&&type==expected;}
bool matches(pros::Motor& m, const r::MotorSpec& s){
    errno=0;const int port=m.get_port();if(errno||port!=(s.native_reversed?-s.port:s.port)){health_read_error=errno!=0;return false;}
    if(!installed(s.port,pros::c::E_DEVICE_MOTOR))return false;
    errno=0;const auto gear=m.get_gearing();if(errno||gear!=s.cartridge){health_read_error=errno!=0;return false;}
    errno=0;const auto faults=pros::c::motor_get_faults(s.port);const int ef=errno||faults==unsigned(PROS_ERR);motor_health::danger(s.port,faults,!ef);
    errno=0;const auto temperature=pros::c::motor_get_temperature(s.port);const int et=errno;
    errno=0;const auto current=pros::c::motor_get_current_draw(s.port);const int ec=errno;
    if(ef||et||ec)health_read_error=true;
    const bool safe=continuity::mechanism_safe(faults,temperature,current,!(ef||et||ec))&&!motor_health::latched(s.port);
    if(!safe)continuity::ledger.note(continuity::Code::mechanism_health,pros::millis(),continuity::Effect::degraded,s.port);
    return safe;
}
bool Adapter::healthy(){
    for(unsigned attempt=0;attempt<3;++attempt){
        health_read_error=false;
        const bool valid=matches(top_,r::lift_top)&&matches(left_,r::lift_left)&&matches(right_,r::lift_right)&&matches(toggle_,r::toggle)&&sensor_.get_port()==r::lift_rotation_port&&installed(r::lift_rotation_port,pros::c::E_DEVICE_ROTATION);
        if(valid)return true;
        // No autonomous continuation is inferred from a re-read. Stop/abort through its existing contract.
        if(mode()==Mode::autonomous||!health_read_error||motor_health::latched(13)||motor_health::latched(14)||motor_health::latched(15)||motor_health::latched(19))return false;
        const bool lift_zero=write_lift({});const bool toggle_zero=write_toggle(0);
        if(!lift_zero||!toggle_zero)return false;
        if(attempt<2)pros::delay(10);
    }
    return false;
}