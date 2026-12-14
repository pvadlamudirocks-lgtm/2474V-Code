void drain_native(){
    if(!odom_started.load())return; // No native motion can have started without odometry startup.
    // Cancellation is not a join in 0.5.6. Keep output revoked while a synchronous
    // zero-speed stock motion obtains/releases the native motion mutex.
    chassis.cancelAllMotions();
    auto p=chassis.getPose();
    chassis.turnToHeading(std::isfinite(p.theta)?p.theta:0,1,{.maxSpeed=0},false);
}
