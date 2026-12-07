bool encoder_ok=true;
    for(auto* group:{&hw::left,&hw::right}){
        const bool gearing=checked_write([&]{return group->set_gearing_all(pros::MotorGears::blue);});
        const bool units=checked_write([&]{return group->set_encoder_units_all(pros::MotorUnits::rotations);});
        const bool tare=checked_write([&]{return group->tare_position_all();});
        encoder_ok=encoder_ok&&gearing&&units&&tare;
    }
    drive_feedback_ready=encoder_ok;