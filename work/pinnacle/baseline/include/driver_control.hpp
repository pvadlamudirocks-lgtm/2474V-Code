#pragma once
#include <cstdint>
#include <optional>

// Phase 2B: no PROS dependencies, no global devices or tasks.
namespace robot::driver {
struct Pair { int left = 0, right = 0; };
struct Input { int y = 0, x = 0; bool up_edge = false; };
std::optional<Pair> arcade_mix(int y, int x);
int command_to_mv(int command);

enum class Units { counts, rotations, degrees, unknown };
struct Encoder { double position = 0; Units units = Units::unknown; bool blue = false; };
struct Feedback {
    Encoder left, right; // signed first motor only, no averaging
    std::uint32_t epoch = 0; // external owner MUST advance on tare/reconfiguration
    std::uint32_t sampled_ms = 0;
    bool valid = false;
};
struct Position { double left = 0, right = 0; };
// Nominal legacy scale; not a claim of measured legacy encoder units.
std::optional<double> legacy_inches(Encoder reading);
std::optional<Position> normalize(Feedback feedback, std::uint32_t now_ms);
constexpr std::uint32_t max_feedback_age_ms = 100; // provisional commissioning limit
constexpr std::uint32_t startup_inhibit_ms = 1500;

enum class Brake { brake, coast };
enum class Fault { none, not_qualified, input, feedback, epoch_changed, mode, hardware, ownership };
struct Mode { bool disabled = true; bool autonomous = false; std::uint32_t uptime_ms = 0; };
using Ticket = std::uint64_t;
// All calls MUST be serialized by a future single lifecycle owner/lock.
// This models leases, not a native worker join or a thread-safe scheduler.
class Ownership {
public:
    Ownership() = default;
    Ownership(const Ownership&) = delete;
    Ownership& operator=(const Ownership&) = delete;
    Ticket request_quiescence(); // rejected while driver owns or a fault is latched
    bool acknowledge_quiescence(Ticket ticket); // ONLY after last possible native write and stop
    bool grant_driver(Ticket ticket, Mode mode);
    bool release_driver(Ticket ticket, bool clean_stop); // after stop; false latches fault
    bool owns(Ticket ticket) const;
    bool permits(Ticket ticket, Mode mode) const;
private:
    enum class State { blocked, waiting, ready, driver, faulted };
    State state_ = State::blocked;
    Ticket generation_ = 0;
};

class Control {
public:
    bool begin(Feedback sample, std::uint32_t now_ms, bool legacy_scale_qualified);
    std::optional<Pair> step(Input input, Feedback sample, std::uint32_t now_ms);
    Brake brake() const { return coast_ ? Brake::coast : Brake::brake; }
    Position targets() const { return targets_; }
    Fault fault() const { return fault_; }
    void end() { active_ = false; }
private:
    bool fail(Fault fault);
    Position targets_{};
    std::uint32_t epoch_ = 0;
    Units left_units_ = Units::unknown, right_units_ = Units::unknown;
    bool active_ = false, coast_ = false;
    Fault fault_ = Fault::none;
};

// Thin interface, usable with fake hardware. No objects are instantiated by main.cpp.
class Hardware {
public:
    virtual ~Hardware() = default;
    virtual Mode mode() = 0;
    virtual std::optional<Input> read_input() = 0;
    virtual Feedback read_feedback() = 0;
    virtual bool set_brake(Brake mode) = 0;
    virtual bool write_mv(Pair millivolts) = 0; // attempt BOTH sides even on failure; zero allowed on disable
};
// Caller owns serialization and lifetime. Do not expose these methods to competing tasks.
class Session {
public:
    Session(Ownership& ownership, Hardware& hardware) : owner_(ownership), hw_(hardware) {}
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    bool begin(Ticket lease, bool legacy_scale_qualified);
    bool tick(Ticket lease);
    bool stop(Ticket lease); // owner only, zero then BRAKE then revoke; no automatic ack
    Fault fault() const { return fault_; }
    const Control& control() const { return control_; }
private:
    bool fail(Fault fault, Ticket lease);
    Ownership& owner_;
    Hardware& hw_;
    Control control_{};
    Ticket lease_ = 0;
    bool active_ = false;
    Fault fault_ = Fault::none;
};
} // namespace robot::driver
