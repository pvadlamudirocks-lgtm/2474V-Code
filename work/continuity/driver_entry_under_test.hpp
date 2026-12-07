
    if(!begin_driver()){
        // Stay in the existing driver period at zero while an active health condition resolves.
        while(driver_health_recovery_pending()){
            driver_heartbeat();
            if(health_recovery_neutral()&&begin_driver())break;
            pros::delay(50);
        }
        if(driver_health_recovery_pending()||std::strcmp(stop_reason(),"driver")!=0)return;
    }
