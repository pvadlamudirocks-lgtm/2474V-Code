const auto arrived=[&](float x,float y,float h,bool position,bool heading,bool transit=false){
        const auto q=chassis.getPose();
        return std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.theta)&&
            (!position||std::hypot(q.x-x,q.y-y)<=(transit?transit_position_tol:position_tol))&&
            (!heading||std::abs(std::remainder(double(q.theta-h),360.0))<=(transit?transit_heading_tol:heading_tol));
    };