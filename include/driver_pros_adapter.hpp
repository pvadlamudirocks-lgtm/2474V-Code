#pragma once
#include "driver_control.hpp"
#include "pros/misc.hpp"
#include "pros/motor_group.hpp"

namespace robot::driver {
// Inactive adapter: no device construction, no tasks. Future lifecycle must supply
// the SAME motor groups used by LemLib, and a serialized feedback-origin epoch.
class ProsHardware final : public Hardware {
public:
    ProsHardware(pros::MotorGroup& left, pros::MotorGroup& right,
                 pros::Controller& controller, const std::uint32_t& origin_epoch)
        : left_(left), right_(right), controller_(controller), epoch_(origin_epoch) {}
    Mode mode() override;
    std::optional<Input> read_input() override;
    Feedback read_feedback() override;
    bool set_brake(Brake mode) override;
    bool write_mv(Pair millivolts) override;
private:
    bool groups_valid() const;
    pros::MotorGroup& left_;
    pros::MotorGroup& right_;
    pros::Controller& controller_;
    const std::uint32_t& epoch_;
};
} // namespace robot::driver
