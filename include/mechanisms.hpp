#pragma once
#include "lift_control.hpp"
namespace robot::mechanisms {
enum class Mode { disabled, driver, autonomous };
enum class ToggleResult { idle, running, reached, cancelled, fault };
struct DriverInput { bool l1=false,l2=false,down_edge=false,r1_edge=false,b=false,x=false; int automatic_toggle=0; };
struct Qualification { bool home_confirmed=false, lift_limits=false, lift_feedback=false, claw_polarity=false, toggle_direction=false; };
struct Status { LiftStatus lift; ToggleResult toggle=ToggleResult::idle; bool claw_known=false, claw_open=false, fault=false; bool preset_accepted=false; };
class Hardware {
public:
    virtual ~Hardware()=default;
    virtual Mode mode()=0;
    virtual bool healthy()=0; // lift motors and P16 only; Toggle checked by its writer
    virtual bool prepare_lift()=0; // configure native direction and BRAKE; no tare
    virtual bool reset_lift_position()=0;
    virtual double lift_position()=0;
    virtual bool write_lift(LiftOutput out)=0; // all 3 writes attempted even on failure
    virtual bool write_toggle(int command)=0; // logical signed command, zero stops
    virtual bool write_claw(bool open)=0; // commanded state only
};
// Single serialized lifecycle owner only. No live instances in Phase 2C.
// Caller must stop on mode changes, service at <=5ms during pulse, <=10ms otherwise.
class Mechanisms {
public:
    explicit Mechanisms(Hardware& hw): hw_(hw) {}
    Mechanisms(const Mechanisms&)=delete;
    Mechanisms& operator=(const Mechanisms&)=delete;
    bool initialize_once(Qualification q,std::uint32_t now);
    // Driver commissioning only: caller requires physical bottom at program start; may initialize disabled. Not full qualification.
    bool initialize_driver_commissioning_once(bool home_confirmed,std::uint32_t now);
    // Called only from program initialize(), before any session is granted. Zero/config only.
    bool initialize_driver_startup_once(bool home_confirmed,std::uint32_t now);
    void authorize_autonomous(Qualification q){auton_enabled_=q.home_confirmed&&q.lift_limits&&q.lift_feedback&&q.claw_polarity&&q.toggle_direction;}
    bool begin(Mode mode,std::uint32_t now);
    bool driver_tick(DriverInput in,std::uint32_t now);
    bool auton_target(double deg,std::uint32_t timeout,Finish finish,std::uint32_t now);
    bool auton_target_height(double inches,geometry::HeightReference reference,std::uint32_t timeout,Finish finish,std::uint32_t now);
    bool pinnacle_claw(bool open); // Dedicated bounded route owns lift; caller holds mechanism lock.
    bool auton_claw(bool open); // later scoring helper must authorize based on actual arrival
    bool auton_toggle(std::uint32_t duration,std::uint32_t now);
    bool auton_tick(std::uint32_t now);
    bool stop_lift();
    bool stop(); // both motor systems; no pneumatic change, no sensor reset
    Status status() const;
private:
    bool initialize_hardware_once(std::uint32_t now);
    bool authorized(Mode mode);
    bool fail();
    bool output(LiftOutput out);
    bool claw(bool open);
    bool toggle(int command);
    Hardware& hw_; LiftControl lift_{}; Qualification q_{};
    Mode owner_=Mode::disabled;
    bool auton_enabled_=false;
    bool commissioning_only_=false,attempted_=false,initialized_=false,fault_=false,claw_known_=false,claw_open_=false;
    ToggleResult toggle_result_=ToggleResult::idle;
    std::uint32_t last_=0,pulse_start_=0,pulse_duration_=0;
    bool pulse_active_=false,preset_accepted_=false;
    bool lift_rearm_=false,toggle_rearm_=false;
};
}
