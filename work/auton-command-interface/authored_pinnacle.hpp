void pinnacle_commands() {
    using namespace robot::auton;
    constexpr Pose clear{0.021f, 20.308f, 0};
    constexpr float initial_heading=298.38f;
    constexpr Pose staging{-18.874f, 17.003f, 213.55f};
    constexpr float goal_heading=253.21f;
    constexpr Pose approach{staging.x, staging.y, goal_heading};
    constexpr Pose goal{-26.130f, 15.432f, goal_heading};
    constexpr double clearance=361.67;
    runAutonomous({
        setStartPose(0, 0, 0),
        closeClaw(),
        moveToPoint(clear, 3500, {.maxSpeed=65}).stage(4),
        checkPosition(clear), // <=2 inches
        turnToHeading(initial_heading, 2200, {.maxSpeed=55}).stage(5),
        checkHeading(initial_heading), // <=8 degrees
        moveToPoint(staging, 3500, {.maxSpeed=65}).stage(8),
        checkPosition(staging),
        turnToHeading(staging.heading, 900, {.maxSpeed=55}).stage(10),
        requireLiftStaging(staging), // <=2 inches AND <=8 degrees
        raiseLift(clearance).stage(11),
        waitForLift(), // 4 degrees for 200 ms; PI serviced throughout
        requireLiftClearance(clearance),
        turnToHeading(goal_heading, 1800, {.maxSpeed=55}).stage(12),
        requireApproach(approach), // staging pose AND settled clearance
        moveToPoint(goal, 2500, {.maxSpeed=40}).stage(9),
        checkFinalPosition(goal), // <=1 inch; heading >4 degrees warns only
        lowerLift(0).stage(2),
        waitForLift(),
        holdForRelease(200).stage(3),
        verifyRelease(goal), // stopped, <=1 inch, lift settled within 4 degrees
        openClaw(),
        stopAndRelease()
    });
}

// New route from Pinnacle_Route_V3, 2026-11-28. Unloaded open-field test only.
// R2 #2, #4, #6 and first OPEN sample at 30700 ms supply the anchors.
// After verified release, reverse once to R2 #9; no matchloader commands.
void pinnacle_v3() {
    using namespace robot::auton;
    constexpr Pose clear{1.371f, 21.000f, 0.49f};
    constexpr float transit_heading = 279.68f;
    // #4 is the transit endpoint. The later turn shifts the recorded pose
    // by about 0.44 in; retain the same target XY for the executor's staging gate.
    constexpr Pose staging{-20.051f, 24.764f, 232.50f};
    constexpr Pose goal{-28.117f, 18.323f, 232.50f};
    constexpr Pose backoff{-25.665f, 19.691f, 232.95f};
    constexpr double clearance = 237.04;
    telemetry::printf("PINNACLE V3 PRELOAD + BACKOFF: unloaded only; clearance=237.04; release target=0; no matchloader\n");
    runAutonomous({
        setStartPose(0, 0, 0),
        closeClaw(),
        moveToPoint(clear, 3500, {.maxSpeed=65}).stage(4),
        checkPosition(clear),
        // Combine the two same-direction manual turns before the transit.
        turnToHeading(transit_heading, 2200, {.maxSpeed=55}).stage(5),
        checkHeading(transit_heading),
        moveToPoint(staging, 3500, {.maxSpeed=65}).stage(8),
        checkPosition(staging),
        // Align once before raising; no extra turn at raised lift height.
        turnToHeading(staging.heading, 1800, {.maxSpeed=55}).stage(10),
        requireLiftStaging(staging),
        raiseLift(clearance).stage(11),
        waitForLift(),
        requireLiftClearance(clearance),
        requireApproach(staging),
        moveToPoint(goal, 2500, {.maxSpeed=40}).stage(9),
        checkFinalPosition(goal),
        lowerLift(0).stage(2),
        waitForLift(),
        holdForRelease(200).stage(3),
        verifyRelease(goal),
        openClaw(),
        moveToPoint(backoff, 2000, {.forwards=false,.maxSpeed=30}).stage(13),
        checkPosition(backoff),
        stopAndRelease()
    });
}

// Calibration-only route: preserve confirmed motion, release at measured endpoint, no retreat.
void pinnacle_calibration() {
    using namespace robot::auton;
    constexpr Pose clear{1.371f, 21.000f, 0.49f};
    constexpr float transit_heading = 279.68f;
    // #4 is the transit endpoint. The later turn shifts the recorded pose
    // by about 0.44 in; retain the same target XY for the executor's staging gate.
    constexpr Pose staging{-20.051f, 24.764f, 232.50f};
    constexpr Pose goal{-30.981f, 17.934f, 244.10f};
    // Measured scoring endpoint confirmed by the driver; not a motion target.
    constexpr Pose release_anchor{-29.327f, 19.132f, 243.70f};
    constexpr double clearance = 237.04;
    telemetry::printf("PINNACLE CALIBRATION: V3 setback with raised-lift moveToPose 244.10; target shifted 3 inches forward; automatic claw release; no retreat\n");
    runAutonomous({
        setStartPose(0, 0, 0),
        closeClaw(),
        moveToPoint(clear, 3500, {.maxSpeed=65}).stage(4),
        checkPosition(clear),
        // Combine the two same-direction manual turns before the transit.
        turnToHeading(transit_heading, 2200, {.maxSpeed=55}).stage(5),
        checkHeading(transit_heading),
        moveToPoint(staging, 3500, {.maxSpeed=65}).stage(8),
        checkPosition(staging),
        // Align once before raising; no extra turn at raised lift height.
        turnToHeading(staging.heading, 1800, {.maxSpeed=55}).stage(10),
        requireLiftStaging(staging),
        raiseLift(clearance).stage(11),
        waitForLift(),
        requireLiftClearance(clearance),
        requireApproach(staging),
        // Finish XY and heading together while lift is at clearance.
        moveToPose(goal, 2500, {.lead=.6f, .maxSpeed=40}).stage(9),
        checkFinalPosition(goal),
        lowerLift(0).stage(2),
        waitForLift(),
        holdForRelease(200).stage(3),
        verifyRelease(release_anchor),
        openClaw(),
        stopForCalibration().stage(14)
    });
    if(std::strcmp(robot::stop_reason(), "pinnacle commands complete")==0){
        const auto q=chassis.getPose();
        telemetry::printf("CALIBRATION ARRIVAL x=%.3f y=%.3f h=%.2f; see PINNACLE CLAW OPEN or CALIBRATION RELEASE SKIPPED; R2 before and after correction once ROUTE START appears\n",q.x,q.y,q.theta);
    }else telemetry::printf("CALIBRATION NOT READY reason=%s; do not adjust on this run\n",robot::stop_reason());
}

void pinnacle_optimized() {
    using namespace robot::auton;
    // New positive-X route from the manually recorded preload; exclude wall pin.
    // X/Y in inches; heading CW from +Y. Lift in P16 degrees.
    constexpr RecordedPreload route{
        .clear={-0.021f,3.278f,0.06f}, // before recorded right turn
        .goal={13.762f,9.899f,62.51f}, // first claw opening
        .retreat={5.412f,6.794f,65.48f}, // first reverse endpoint
        .clearance=280.81, // initial smaller lift, not later 393/432 excursion
        .score=117.60,
        .toggle_ms=395, // restore original EZ-Template full-power pulse
        .clear_speed=35,.turn_speed=45,.approach_speed=45,.reverse_speed=40
    };
    if constexpr(selected == Test::pinnacle_skills) {
        // Recorded Nov 28: markers 1..5 plus clearance detour from continuous samples.
        // IMPORTANT: actual pickup was -55.55 P16 degrees; below qualified envelope.
        // Zero is an UNLOADED route-test substitute, NOT a verified stack-grab height.
        constexpr RecordedStack stack{
            .open={10.809f,3.588f,123.05f},
            .grab={14.771f,1.299f,144.42f},
            .retreat={8.955f,9.139f,136.78f},
            .align_forward={9.657f,6.833f,104.76f},
            .align_reverse={4.897f,8.736f,106.16f},
            .staging={5.139f,8.818f,77.78f},
            .goal={12.903f,11.154f,74.97f},
            .release={12.871f,11.140f,74.87f},
            .pickup=0.0,.recorded_pickup=-55.55,.carry=281.08,.score=113.64, // #3 and #4 differ by only 0.97 degrees
            .approach_speed=30,.reverse_speed=35,.turn_speed=40
        };
        runRecordedPreload(route,&stack);
    } else if constexpr(selected == Test::pinnacle_second_score) {
        // Rerecorded Nov 28: available log begins at ms=21740, already OPEN.
        // Direct approach from first retreat to that sample is INFERRED, open field only.
        // Negative pickup angles are unqualified; use zero for both unloaded stages.
        constexpr RecordedSecondScore second{
            .open={15.176f,28.518f,37.15f},
            .grab={16.293f,29.783f,36.96f},
            .return_stage={16.565f,23.360f,165.32f},
            .turn_pose={15.785f,28.946f,166.41f},
            .goal={17.310f,21.845f,157.17f},
            .release={17.295f,21.867f,156.92f},
            .open_height=0.0,.recorded_open_height=-44.83,
            .grab_height=0.0,.recorded_grab_height=-44.92,.clearance=330.38,.score=63.54,
            .approach_speed=40,.turn_speed=40
        };
        runRecordedPreload(route,nullptr,&second);
    } else runRecordedPreload(route);
}

