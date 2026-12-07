#include "chassis.hpp"
#include "robot_config.hpp"
namespace r=robot_config;
namespace hw {
DriveMotors left({-6,4},pros::MotorGears::blue,pros::MotorUnits::rotations);
DriveMotors right({-3,2},pros::MotorGears::blue,pros::MotorUnits::rotations);
pros::Imu imu(20);
pros::Rotation vertical(7),horizontal(5);
pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::Motor lift_top(13,pros::MotorGears::green),lift_left(14,pros::MotorGears::green),lift_right(15,pros::MotorGears::green);
pros::Motor toggle(-19,pros::MotorGears::green);
pros::Rotation lift_rotation(16);
}
// LIVE PID TUNING. Starting values, not physical qualification.
lemlib::ControllerSettings lateral_controller(24,0.2,12,1.5,0.5,150,0.5,300,3);
lemlib::ControllerSettings angular_controller(3.5,0,10,0,1.5,150,3,300,0);
// 11.25in track, 2.75in wheel, 450 wheel RPM; horizontal drift remains provisional 2.
lemlib::Drivetrain drivetrain(&hw::left,&hw::right,11.25,2.75,450,2);
// Positive vertical offset is RIGHT; positive horizontal offset is FRONT.
// Both verified Rotation directions remain non-reversed. Horizontal measurement is left-positive.
lemlib::TrackingWheel vertical_tracker(&hw::vertical,1.9585,0.500,1);
lemlib::TrackingWheel horizontal_tracker(&hw::horizontal,2.000,1.375,1);
lemlib::OdomSensors odometry(&vertical_tracker,nullptr,&horizontal_tracker,nullptr,&hw::imu);
lemlib::Chassis chassis(drivetrain,lateral_controller,angular_controller,odometry);
