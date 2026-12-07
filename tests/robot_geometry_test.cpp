#include "robot_geometry.hpp"
#include "pinnacle_config.hpp"
#include "pinnacle_authoring.hpp"
#include "lift_control.hpp"
#include "v8_lift_service.hpp"
#include "mechanisms.hpp"
#include <cassert>
#include <cstdio>
#include <limits>
using namespace robot;
using namespace robot::geometry;
static bool near(double a,double b){return std::abs(a-b)<1e-9;}
static void point(std::optional<Point> actual,Point expected){assert(actual);assert(near(actual->x,expected.x));assert(near(actual->y,expected.y));}
struct LiftHardware:mechanisms::Hardware{
 mechanisms::Mode selected=mechanisms::Mode::disabled;double position=0;bool healthy_value=true;int last=0,resets=0;
 mechanisms::Mode mode()override{return selected;}bool healthy()override{return healthy_value;}
 bool prepare_lift()override{return true;}bool reset_lift_position()override{++resets;position=0;return true;}
 double lift_position()override{return position;}bool write_lift(mechanisms::LiftOutput out)override{last=out.value;return true;}
 bool write_toggle(int)override{return true;}bool write_claw(bool)override{return true;}
};
int main(){
 assert(near(toCenter(vertical.position_r).x,.475)&&near(toCenter(vertical.position_r).y,-4.25));
 assert(near(toCenter(horizontal.position_r).x,-1.125)&&near(toCenter(horizontal.position_r).y,1));
 const auto r=toRedDot(toCenter({3,8}));assert(r.x==3&&r.y==8);
 assert(near(chassis_corners_r[1].y-chassis_corners_r[2].y,longitudinal_bound));
 assert(near(chassis_corners_r[0].y,chassis_corners_r[1].y));
 assert(near(chassis_corners_r[2].y,chassis_corners_r[3].y));
 assert(near(longitudinal_bound,15.50));
 assert(near(toCenter(chassis_corners_r[0]).y,7.75));
 assert(near(toCenter(chassis_corners_r[2]).y,-7.75));
 assert(near(drive_wheels_r[1].y-center_from_red_dot.y,2));
 constexpr Point expected_c[]={{14.125,21.25},{11.25,15.875},{5.875,18.75},{8.75,24.125}};
 constexpr Point expected_pin_center[]={{100.375,191.125},{91.125,199.625},{99.625,208.875},{108.875,200.375}};
 constexpr Point expected_sensor[]={{5.225,22.25},{12.25,24.775},{14.775,17.75},{7.75,15.225}};
 constexpr Point expected_beam[]={{-1,0},{0,1},{1,0},{0,-1}};
 for(unsigned i=0;i<4;++i){
  const double h=90*i;point(centerPositionFromRedDot({10,20},h),expected_c[i]);
  point(redDotPositionFromCenter(expected_c[i],h),{10,20});
  point(centerPositionForCollectionPin({100,200},h),expected_pin_center[i]);
  const auto ray=sensorRayFromCenter({10,20},h,left_sensor);assert(ray);
  point(ray->origin,expected_sensor[i]);point(ray->direction,expected_beam[i]);
  assert(near(ray->heading,std::fmod(270+h,360)));
 }
 point(centerPositionFromRedDot({10,20},450),expected_c[1]);
 point(centerPositionFromRedDot({10,20},-90),expected_c[3]);
 assert(!rotateToField({NAN,0},0)&&!rotateToField({0,0},INFINITY));
 assert(!centerPositionFromRedDot({INFINITY,0},0));
 assert(!centerPositionForCollectionPin({100,200},0,179.39));
 assert(!centerPositionForCollectionPin({100,200},NAN));
 auto bad=left_sensor;bad.yaw=NAN;assert(!sensorRayFromCenter({0,0},0,bad));
 assert(!front_sensor&&!right_sensor&&!left_sensor_wall_qualified&&left_sensor_y_assumed);
 assert(near(pinnacle::config::geometry[0].x,-4.775)&&near(pinnacle::config::geometry[0].y,2.25));
 assert(!std::isfinite(pinnacle::config::geometry[1].x)&&!std::isfinite(pinnacle::config::geometry[2].x));
 assert(!pinnacle::config::apply_distance_corrections&&!pinnacle::config::shadow_localization_enabled);
 assert(!pinnacle::config::geometry[0].calibrated);
 assert(near(offsets(false).vertical,1.2)&&near(offsets(false).horizontal,2));
 assert(near(offsets(true).vertical,.475)&&near(offsets(true).horizontal,1));
 assert(near(selected_offsets.vertical,experimental_tracking?.475:1.2));
 assert(near(selected_offsets.horizontal,experimental_tracking?1:2));
 assert(vertical.effective_diameter==1.9585&&horizontal.effective_diameter==2);
 constexpr HeightReference refs[]{HeightReference::lower,HeightReference::upper,HeightReference::midpoint};
 for(auto ref:refs){
  for(const auto& m:lift_measurements){
   const double expected=ref==HeightReference::lower?m.lower:ref==HeightReference::upper?m.upper:(m.lower+m.upper)/2;
   assert(liftHeight(m.degrees,ref)&&*liftHeight(m.degrees,ref)==expected);
   assert(liftDegrees(expected,ref)&&*liftDegrees(expected,ref)==m.degrees);
  }
  for(unsigned i=1;i<lift_measurements.size();++i){
   const auto& a=lift_measurements[i-1];const auto& b=lift_measurements[i];
   const double angle=(a.degrees+b.degrees)/2;
   const double expected=(*measuredHeight(a,ref)+*measuredHeight(b,ref))/2;
   assert(near(*liftHeight(angle,ref),expected)&&near(*liftDegrees(expected,ref),angle));
  }
  for(double angle=0;angle<=594;angle+=1){const auto h=liftHeight(angle,ref);assert(h&&near(*liftDegrees(*h,ref),angle));}
  assert(!liftHeight(-.01,ref)&&!liftHeight(594.94,ref)&&!liftHeight(NAN,ref));
  assert(!liftDegrees(*measuredHeight(lift_measurements.front(),ref)-.001,ref));
  assert(!liftDegrees(*measuredHeight(lift_measurements.back(),ref)+.001,ref));
  assert(!liftDegrees(INFINITY,ref));
 }
 assert(!liftHeight(0,static_cast<HeightReference>(99))&&!liftDegrees(6,static_cast<HeightReference>(99)));
 assert(near(*liftHeight(179.39,HeightReference::midpoint),7.5));
 assert(near(*liftHeight(594.93,HeightReference::midpoint),22.375));
 mechanisms::LiftControl height,degree;assert(height.establish_home(0,0)&&degree.establish_home(0,0));
 assert(height.target_height(6,HeightReference::lower,4000,mechanisms::Finish::stop,false,0,10));
 assert(degree.target(179.39,4000,mechanisms::Finish::stop,false,0,10));
 for(unsigned now=20;now<=60;now+=10){const auto a=height.update(50,now),b=degree.update(50,now);assert(a.value==b.value&&a.velocity==b.velocity&&a.power==b.power);}
 assert(!height.target_height(21,HeightReference::lower,4000,mechanisms::Finish::stop,false,50,70));
 assert(!height.target_height(6,HeightReference::lower,0,mechanisms::Finish::stop,false,50,70));
 assert(!height.target_height(6,HeightReference::lower,4000,mechanisms::Finish::hold,false,50,70));
 assert(!height.target_height(NAN,HeightReference::lower,4000,mechanisms::Finish::stop,false,50,70));
 assert(height.status().target==179.39); // rejected requests leave existing target unchanged
 const auto raised=auton::raiseLiftHeight(6,HeightReference::lower);
 assert(raised.kind==auton::Kind::raise&&raised.degrees==auton::raiseLift(179.39).degrees);
 const auto lowered=auton::lowerLiftHeight(1.85,HeightReference::lower);
 assert(lowered.kind==auton::Kind::lower&&lowered.degrees==0);
 assert(!std::isfinite(auton::raiseLiftHeight(21,HeightReference::lower).degrees));
 const auto stage=pinnacle::author::liftHeight(13.25,HeightReference::upper,4000);
 assert(stage.action==pinnacle::Action::lift&&stage.lift==271.23&&stage.timeout==4000);
 assert(!std::isfinite(pinnacle::author::liftHeight(23.75,HeightReference::upper,4000).lift));
 auton::V8LiftService native;assert(native.begin(0,0));assert(!native.target(594.93,1000,0,10));
 LiftHardware hw;mechanisms::Mechanisms mechanism(hw);
 assert(!mechanism.auton_target_height(6,HeightReference::lower,1000,mechanisms::Finish::stop,0));
 assert(mechanism.initialize_once({true,true,true,true,true},0));
 hw.selected=mechanisms::Mode::autonomous;assert(mechanism.begin(hw.selected,10));
 assert(!mechanism.auton_target_height(21,HeightReference::lower,1000,mechanisms::Finish::stop,10));
 assert(mechanism.auton_target_height(6,HeightReference::lower,1000,mechanisms::Finish::stop,10));
 assert(mechanism.status().lift.target==179.39&&hw.resets==1);
 hw.selected=mechanisms::Mode::disabled;assert(!mechanism.auton_tick(20)&&hw.last==0);
 std::puts("PASS surveyed frames, cardinal headings, pin inverse, sensor rays, tracking selections, five-point/inverse lift interpolation, invalid inputs and unchanged degree control/envelopes");
}
