#pragma once
#include "driver_control.hpp"
#include "mechanisms.hpp"
#include <optional>
namespace robot::lifecycle {
// All methods called by ONE persistent owner. No asynchronous navigation or
// other writer may exist while this driver-only runtime owns the devices.
struct Qualification {
    bool drive_mapping=false, encoder_scale=false, exclusive_driver_only=false;
    mechanisms::Qualification mechanisms{};
};
class Buttons {
public:
    virtual ~Buttons()=default;
    virtual std::optional<mechanisms::DriverInput> read()=0;
};
enum class State { uninitialized, idle, driver, fault, halted };
enum class Reason { none, unqualified, startup_mode, startup_failure, mode_mismatch,
                    ownership, driver_failure, mechanism_failure, input_failure,
                    update_gap, stop_failure };
struct Status {
    State state=State::uninitialized;
    Reason reason=Reason::none;
    driver::Fault drive_fault=driver::Fault::none;
    mechanisms::Status mechanisms{};
    bool cleanup_confirmed=true; // false also includes a latched mechanism fault, not proof of motion
};
class DriverOnlyRuntime final {
public:
    DriverOnlyRuntime(driver::Hardware& drive, mechanisms::Hardware& mech, Buttons& buttons)
      : drive_(drive),mech_hw_(mech),buttons_(buttons),driver_session_(owner_,drive),mech_(mech) {}
    DriverOnlyRuntime(const DriverOnlyRuntime&)=delete;
    DriverOnlyRuntime& operator=(const DriverOnlyRuntime&)=delete;
    // Requires actual disabled mode, supported/home lift and independently verified qualification.
    // Never automatically called by tick. No startup reset on driver/auton transitions.
    bool initialize(Qualification q);
    // Call every ~10 ms from persistent serialized owner, including when disabled.
    // Auton is deliberately idle. No autonomous motion interface exists here.
    bool tick();
    // Permanent disarm for this instance. Returns stop acknowledgement, not physical proof.
    bool halt();
    Status status() const;
private:
    bool modes_match(driver::Mode mode);
    bool start_driver(driver::Mode mode);
    bool stop_outputs();
    bool fail(Reason reason);
    driver::Hardware& drive_;
    mechanisms::Hardware& mech_hw_;
    Buttons& buttons_;
    driver::Ownership owner_{};
    driver::Session driver_session_;
    mechanisms::Mechanisms mech_;
    driver::Ticket lease_=0;
    State state_=State::uninitialized;
    Reason reason_=Reason::none;
    bool startup_attempted_=false, mech_attempted_=false, cleanup_confirmed_=true;
    std::uint32_t initialized_ms_=0,last_tick_=0;
};
} // namespace robot::lifecycle
