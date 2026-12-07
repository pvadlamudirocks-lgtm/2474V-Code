if(!driver_output(output,!arcade_fallback&&policy.coast())){
            if(driver_health_recovery_pending()){
                armed=false;policy.reset();heading.reset();previous_r1=previous_down=false;
                if(health_recovery_neutral())recover_driver_output();
                pros::delay(50);continue; // no nonzero retry and no historical-health attempt limit
            }
            // Up to three recoveries per driver period, only when stopped outputs
            // and ownership are verified. New input must pass neutral rearm.
            if(recoveries>=3||!recover_driver_output())break;
            ++recoveries;armed=false;policy.reset();heading.reset();
            previous_r1=false;previous_down=false;pros::delay(10);continue;
        }