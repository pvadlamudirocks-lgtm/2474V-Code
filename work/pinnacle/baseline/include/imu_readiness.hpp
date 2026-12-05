#pragma once
namespace robot::commissioning {
// PROS 4.2.1 raw status includes mounting orientation bits; bit 0 is calibration.
constexpr bool imu_status_ready(unsigned status) {
    return status < 0xffu && (status & 1u) == 0u;
}
}
