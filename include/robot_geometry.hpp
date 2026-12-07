#pragma once
#include <array>
#include <cmath>
#include <optional>

// December 6 physical survey. Inches, +X right, +Y forward; clockwise degrees.
// R is the red-dot survey point. C is the geometric axle midpoint, NOT a
// physically qualified turning center. Geometry never grants output authority.
namespace robot::geometry {
struct Point { double x=0, y=0; };
inline constexpr Point center_from_red_dot{4.125,1.250};
inline constexpr std::array<Point,4> chassis_corners_r{{{-3,9},{10.75,9.25},{-3,-6.5},{10.75,-6.25}}};
inline constexpr double chassis_width=13.75, left_length=15.50, right_length=15.50;
inline constexpr double longitudinal_bound=15.75, lower_left_edge_x=-3, upper_left_edge_x=-2.90;
inline constexpr std::array<Point,6> drive_wheels_r{{{-1.5,6.5},{-1.5,3.25},{-1.5,-4},{9.75,6.5},{9.75,3.25},{9.75,-4}}};
inline constexpr bool right_axle_y_assumed=true;
inline constexpr double track_width=11.25, wheelbase=10.50, front_middle_spacing=3.25;
inline constexpr double middle_rear_spacing=7.25, middle_ahead_of_center=2.00;
inline constexpr double drive_diameter=2.75, drive_wheel_rpm=450;
constexpr Point toCenter(Point r){return {r.x-center_from_red_dot.x,r.y-center_from_red_dot.y};}
constexpr Point toRedDot(Point c){return {c.x+center_from_red_dot.x,c.y+center_from_red_dot.y};}
inline bool finite(Point p){return std::isfinite(p.x)&&std::isfinite(p.y);}
inline constexpr double radians=3.14159265358979323846/180.0;
inline std::optional<Point> rotateToField(Point body,double heading){
 if(!finite(body)||!std::isfinite(heading))return std::nullopt;
 const double h=std::remainder(heading,360.0)*radians;
 return Point{body.x*std::cos(h)+body.y*std::sin(h),-body.x*std::sin(h)+body.y*std::cos(h)};
}
inline std::optional<Point> centerPositionFromRedDot(Point red_dot_world,double heading){
 const auto d=rotateToField(center_from_red_dot,heading);
 if(!finite(red_dot_world)||!d)return std::nullopt;
 return Point{red_dot_world.x+d->x,red_dot_world.y+d->y};
}
inline std::optional<Point> redDotPositionFromCenter(Point center_world,double heading){
 const auto d=rotateToField(center_from_red_dot,heading);
 if(!finite(center_world)||!d)return std::nullopt;
 return Point{center_world.x-d->x,center_world.y-d->y};
}
struct Tracker {Point position_r;double physical_diameter,effective_diameter,legacy_offset;};
inline constexpr Tracker vertical{{4.600,-3.000},2.000,1.9585,1.200};
inline constexpr Tracker horizontal{{3.000,2.250},2.000,2.000,2.000};
struct TrackingOffsets {double vertical,horizontal;};
inline constexpr TrackingOffsets existing_offsets{vertical.legacy_offset,horizontal.legacy_offset};
inline constexpr TrackingOffsets experimental_offsets{toCenter(vertical.position_r).x,toCenter(horizontal.position_r).y};
#ifndef VALKYRIE_TRACKING_GEOMETRY
#define VALKYRIE_TRACKING_GEOMETRY 0
#endif
static_assert(VALKYRIE_TRACKING_GEOMETRY==0||VALKYRIE_TRACKING_GEOMETRY==1,"Tracking geometry: 0 existing, 1 unqualified geometric C candidate");
constexpr TrackingOffsets offsets(bool experimental){return experimental?experimental_offsets:existing_offsets;}
inline constexpr bool experimental_tracking=VALKYRIE_TRACKING_GEOMETRY==1;
inline constexpr TrackingOffsets selected_offsets=offsets(experimental_tracking);

struct SensorMount {Point position_r;double height,yaw,pitch;};
// Y=9.00-5.50 assumes the reported distance was backward from front-left edge.
inline constexpr SensorMount left_sensor{{-.650,3.500},10.50,270.0,0.0};
inline constexpr bool left_sensor_y_assumed=true, left_sensor_wall_qualified=false;
inline constexpr std::optional<SensorMount> front_sensor=std::nullopt; // P9 absent
inline constexpr std::optional<SensorMount> right_sensor=std::nullopt; // P10 survey pending
struct SensorRay {Point origin,direction;double heading;};
// Caller supplies a world pose of C. This does not establish that legacy odom
// already represents C, and never applies a pose correction.
inline std::optional<SensorRay> sensorRayFromCenter(Point center_world,double heading,const SensorMount& mount){
 if(!finite(center_world)||!std::isfinite(mount.yaw)||!std::isfinite(mount.pitch)||
    !std::isfinite(mount.height)||mount.height<0)return std::nullopt;
 const auto d=rotateToField(toCenter(mount.position_r),heading);
 const auto beam=rotateToField({std::sin(mount.yaw*radians)*std::cos(mount.pitch*radians),
                               std::cos(mount.yaw*radians)*std::cos(mount.pitch*radians)},heading);
 if(!d||!beam)return std::nullopt;
 double yaw=std::fmod(std::remainder(heading,360.0)+std::remainder(mount.yaw,360.0),360.0);
 if(yaw<0)yaw+=360.0;
 return SensorRay{{center_world.x+d->x,center_world.y+d->y},*beam,yaw};
}
inline constexpr Point collection_pin_r{3.750,10.125};
inline constexpr double collection_lift_deg=0, open_inside_gap=4.00, open_outside_width=4.50;
inline constexpr double pin_ahead_of_front_left=1.125, closed_jaw_ahead_of_pin=1.50;
inline constexpr double closed_jaw_beyond_front_left=2.625, open_jaw_beyond_front_left=2.50;
inline constexpr double separately_reported_reach_lift_deg=179.39;
// Only longitudinal reach was also reported at 179.39; a full elevated X/Y
// profile was not measured. Never extrapolate collection geometry up the lift.
inline std::optional<Point> centerPositionForCollectionPin(Point pin_world,double heading,double lift_deg=0){
 if(!finite(pin_world)||!std::isfinite(lift_deg)||lift_deg!=collection_lift_deg)return std::nullopt;
 const auto d=rotateToField(toCenter(collection_pin_r),heading);
 if(!d)return std::nullopt;
 return Point{pin_world.x-d->x,pin_world.y-d->y};
}

enum class HeightReference {lower,upper,midpoint};
struct LiftMeasurement {double degrees,lower,upper;};
inline constexpr std::array<LiftMeasurement,5> lift_measurements{{
 {0.00,1.85,5.00},{179.39,6.00,9.00},{271.23,10.75,13.25},
 {359.21,13.75,16.25},{594.93,21.00,23.75}
}};
inline std::optional<double> measuredHeight(const LiftMeasurement& m,HeightReference ref){
 switch(ref){case HeightReference::lower:return m.lower;case HeightReference::upper:return m.upper;
 case HeightReference::midpoint:return (m.lower+m.upper)/2.0;}return std::nullopt;
}
inline std::optional<double> liftHeight(double degrees,HeightReference ref){
 if(!std::isfinite(degrees)||degrees<lift_measurements.front().degrees||degrees>lift_measurements.back().degrees)return std::nullopt;
 for(unsigned i=0;i<lift_measurements.size();++i){
  const auto h=measuredHeight(lift_measurements[i],ref);if(!h)return std::nullopt;
  if(degrees==lift_measurements[i].degrees)return h;
  if(degrees<lift_measurements[i].degrees){const auto& a=lift_measurements[i-1];
   const double ha=*measuredHeight(a,ref);return ha+(degrees-a.degrees)/
      (lift_measurements[i].degrees-a.degrees)*(*h-ha);}
 }return std::nullopt;
}
inline std::optional<double> liftDegrees(double height,HeightReference ref){
 if(!std::isfinite(height))return std::nullopt;
 const auto first=measuredHeight(lift_measurements.front(),ref),last=measuredHeight(lift_measurements.back(),ref);
 if(!first||!last||height<*first||height>*last)return std::nullopt;
 for(unsigned i=0;i<lift_measurements.size();++i){
  const double h=*measuredHeight(lift_measurements[i],ref);
  if(height==h)return lift_measurements[i].degrees;
  if(height<h){const auto& a=lift_measurements[i-1];const double ha=*measuredHeight(a,ref);
   return a.degrees+(height-ha)/(h-ha)*(lift_measurements[i].degrees-a.degrees);}
 }return std::nullopt;
}
// Calibration coverage is not travel authorization. New command adapters also
// retain the existing bounded native autonomous 400-degree ceiling.
inline constexpr double height_command_ceiling_deg=400.0;
}
