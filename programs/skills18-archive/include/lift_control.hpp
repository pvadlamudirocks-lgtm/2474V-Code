#pragma once
#include "mechanism_config.hpp"
#include "lift_tolerances.hpp"
#include "robot_geometry.hpp"
#include "skills18_settings.hpp"
#include <optional>
namespace robot::mechanisms {
enum class LiftMode { idle, manual, moving, holding, fault };
enum class Finish { stop, hold };
enum class LiftResult { idle, running, reached, limit, timeout, update_gap, cancelled, invalid_feedback, invalid_output, hardware_fault };
struct LiftOutput { bool velocity=false; int value=0; bool power=false; }; // logical positive-up, zero always voltage
struct LiftStatus { LiftMode mode=LiftMode::idle; LiftResult result=LiftResult::idle; double target=0, position=0; bool settled=false; };
// Pure single-owner state machine. No motor writes, timing or tasks.
class LiftControl {
public:
    // Opt-in practice-only inward recovery from a small home feedback excursion.
    // Does not permit a negative target or outward travel.
    static constexpr double practice_home_feedback_floor=-5.0;
    static constexpr double practice_home_settle_tolerance_deg=lift_tolerances::home_deg;
    explicit LiftControl(double settle_tolerance_deg=config::tolerance_deg,bool practice_home_recovery=false,bool skills_negative=false)
      :settle_tolerance_deg_(settle_tolerance_deg),practice_home_recovery_(practice_home_recovery),skills_negative_(skills_negative){}
    bool establish_home(double position, std::uint32_t now);
    // Adopt a previously initialized P16 coordinate without moving or re-zeroing.
    bool adopt_existing_reference(double position, std::uint32_t now);
    bool target(double degrees, std::uint32_t timeout, Finish finish, bool hold_qualified, double position, std::uint32_t now);
    // Height conversion only; retains target() lifecycle, limit and timeout checks.
    // Does not authorize the full measured 594.93-degree range for powered use.
    bool target_height(double inches, geometry::HeightReference reference, std::uint32_t timeout,
                       Finish finish, bool hold_qualified, double position, std::uint32_t now);
    LiftOutput manual(bool up,bool down,double position,std::uint32_t now);
    LiftOutput update(double position,std::uint32_t now);
    void stop(LiftResult reason=LiftResult::cancelled);
    void fault(LiftResult reason);
    bool ready() const { return homed_ && status_.mode!=LiftMode::fault; }
    LiftStatus status() const { return status_; }
private:
    bool sample(double position);
    LiftOutput limited(LiftOutput out);
    const double settle_tolerance_deg_;
    const bool practice_home_recovery_;
    const bool skills_negative_;
    double minTarget()const{return skills_negative_?skills18::min_target:config::min_deg;}
    double lowerStop()const{return skills_negative_?skills18::lower_stop:config::lower_stop_deg;}
    double feedbackFloor()const{return skills_negative_?skills18::feedback_floor:config::min_deg-config::tolerance_deg;}
    LiftStatus status_{};
    bool homed_=false, settling_=false;
    Finish finish_=Finish::stop;
    std::uint32_t start_=0, timeout_=0, last_=0, settle_start_=0;
};
}
