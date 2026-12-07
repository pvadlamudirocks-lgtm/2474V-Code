
                if(now-hold_start>=200u){
                    if(!st.settled)failure="lower hold drift";
                    else {
                        Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return;}
                        Lock lock(mechanism_mutex);if(!lock){lock_timeout("mechanism_mutex");return;}
                        const double release_p=mechanism_hw.lift_position();
                        if(!autonomous_allowed()||!pinnacle_active.load()||!test_mode_ok()||!emergency_clear()||
                           pros::millis()-started>=pinnacle_deadline_ms)failure="final claw mode/A/deadline";
                        else if(!std::isfinite(release_p)||std::abs(release_p-score)>diagnostic_tolerance_deg||
                                chassis.isInMotion()||!arrived(gx,gy,gh,true,school_preload,false))failure="final position or lift drift";
                        else if(!mechanism_controller.pinnacle_claw(true))failure="claw open rejected";
                        else {
                            telemetry::printf("PINNACLE CLAW OPEN ms=%u lift=%.2f\n",(unsigned)(pros::millis()-started),release_p);
                            complete=true;
                        }
                    }
                }
            