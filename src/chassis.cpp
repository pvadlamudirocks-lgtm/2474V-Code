#include "chassis.hpp"
#include "robot_config.hpp"
#include "robot_geometry.hpp"
#include "odometry_requirements.hpp"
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
lemlib::ControllerSettings lateral_controller(16,0.2,12,1.5,0.5,150,0.5,300,3);
lemlib::ControllerSettings angular_controller(3.5,0,18,0,0.75,150,1,300,0);
// 11.25in track, 2.75in wheel, 450 wheel RPM; horizontal drift experimental 8.
lemlib::Drivetrain drivetrain(&hw::left,&hw::right,robot::geometry::track_width,robot::geometry::drive_diameter,robot::geometry::drive_wheel_rpm,8);
// Positive vertical offset is RIGHT; positive horizontal offset is FRONT.
// Both verified Rotation directions remain non-reversed. Horizontal measurement is left-positive.
// Default remains the current 1.200/2.000 pair. Candidate requires an explicit build.
lemlib::TrackingWheel vertical_tracker(&hw::vertical,robot::geometry::vertical.effective_diameter,robot::geometry::selected_offsets.vertical,1);
lemlib::TrackingWheel horizontal_tracker(&hw::horizontal,robot::geometry::horizontal.effective_diameter,robot::geometry::selected_offsets.horizontal,1);
lemlib::OdomSensors odometry(&vertical_tracker,nullptr,nullptr,nullptr,&hw::imu);
lemlib::Chassis chassis(drivetrain,lateral_controller,angular_controller,odometry);





namespace hw {
bool horizontal_tracking_required(){return robot::odometry_requirements::uses(odometry,&horizontal_tracker);}
}
