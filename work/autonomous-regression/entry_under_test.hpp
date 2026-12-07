bool entry_under_test(){
    if(!faulted.load())return true;
    Lock transition(transition_mutex);if(!transition){lock_timeout("transition_mutex");return false;}
    if(!ready||!auton_mode()||!emergency_clear()||stop_pending||!mechanisms_ready||!odom_ready)return false;
    revoke("new autonomous transition",false);drain_native();
    if(stop_pending||!auton_mode()||!emergency_clear())return false;
    low_power=false;
    if(!sensors_healthy()||!native_health(true,false,autons::school_preload_mode()))return false; // school adopts the existing P16 reference, not a near-zero home
    {Lock mechanism(mechanism_mutex);if(!mechanism){lock_timeout("mechanism_mutex");return false;}
        const bool l=mechanism_hw.write_lift({}),t=mechanism_hw.write_toggle(0);
        if(!l||!t||!mechanism_hw.healthy()||!std::isfinite(mechanism_hw.lift_position()))return false;
        const auto status=mechanism_controller.status();
        if(status.fault||status.lift.mode==mechanisms::LiftMode::fault||!status.claw_known)return false;
    }
    {Lock output(output_mutex);if(!output){lock_timeout("output_mutex");return false;}
        if(!raw_zero()||stop_pending||!auton_mode()||!emergency_clear())return false;
        faulted=false;reason="new autonomous entry health verified";
    }
    continuity::ledger.resolve_global(pros::millis());
    telemetry::printf("AUTON ENTRY: previous latch cleared after fresh health and verified zero; no pose reset here\n");
    return true;
}