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