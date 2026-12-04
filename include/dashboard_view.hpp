#pragma once
#include <cmath>
namespace dashboard {
struct Pixel{int x,y;};
inline Pixel bounded(double x,double y){if(!std::isfinite(x)||!std::isfinite(y)||std::abs(x)>1000000||std::abs(y)>1000000)return {-1,-1};return {int(std::lround(x)),int(std::lround(y))};}
inline Pixel local(double x,double y,double cx,double cy){if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(cx)||!std::isfinite(cy))return {-1,-1};return bounded(360+(x-cx)*2,138-(y-cy)*2);}
inline Pixel corner(double x,double y,double h,double sx,double sy){const double r=h*3.141592653589793/180.;return local(x+sx*std::cos(r)+sy*std::sin(r),y-sx*std::sin(r)+sy*std::cos(r),x,y);}
inline bool visible(Pixel p){return p.x>=248&&p.x<=478&&p.y>=36&&p.y<=238;}
struct Landmark{const char* name="";double x=NAN,y=NAN;bool verified=false;};
struct Field {bool surveyed=false;double min_x=NAN,max_x=NAN,min_y=NAN,max_y=NAN,tx=NAN,ty=NAN,yaw=NAN;Landmark landmarks[8]{};};
inline bool valid(const Field& f){return f.surveyed&&std::isfinite(f.tx)&&std::isfinite(f.ty)&&std::isfinite(f.yaw)&&std::isfinite(f.min_x)&&std::isfinite(f.max_x)&&std::isfinite(f.min_y)&&std::isfinite(f.max_y)&&f.max_x>f.min_x&&f.max_y>f.min_y;}
inline Pixel fieldXY(const Field& f,double x,double y){if(!valid(f)||!std::isfinite(x)||!std::isfinite(y))return {-1,-1};const double scale=std::fmin(226/(f.max_x-f.min_x),198/(f.max_y-f.min_y));return bounded(360+(x-(f.min_x/2+f.max_x/2))*scale,138-(y-(f.min_y/2+f.max_y/2))*scale);}
inline Pixel project(const Field& f,double x,double y,double cx,double cy){if(!valid(f))return local(x,y,cx,cy);const double h=f.yaw*3.141592653589793/180.;return fieldXY(f,f.tx+x*std::cos(h)+y*std::sin(h),f.ty-x*std::sin(h)+y*std::cos(h));}
}
