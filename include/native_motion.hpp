#pragma once
#include <atomic>
#include <cstdint>
#include <optional>

namespace robot::navigation {
// Phase 2D.2a: isolated, no hardware/task construction. One supervisor and one worker.
enum class Kind { point, pose, turn, swing };
enum class Direction { shortest, clockwise, counterclockwise };
enum class Intent { settle, transit };
struct Command {
    Kind kind=Kind::point;
    float x=0,y=0,heading=0;
    int timeout_ms=0,max_speed=0,min_speed=0;
    float early_exit=0,lead=0.6F,horizontal_drift=0;
    bool forwards=true,lock_left=true;
    Direction direction=Direction::shortest;
    Intent intent=Intent::settle;
};
// Finite values, native parameter bounds, explicit timeout. 5000 ms is legacy cap,
// NOT a proof that native execution is bounded or an independent watchdog.
bool valid(const Command& c);
struct Pose { double x=0,y=0,heading=0; };
bool finite(Pose p);
// Position/heading checks are odometry-only, never physical scoring authorization.
bool within(const Command& c,Pose p,double xy_tolerance=0.75,double heading_tolerance=3.0);
enum class Result { none, returned, rejected, cancelled, stop_failed };
struct Completion { std::uint32_t ticket=0; Result result=Result::none; };
class Backend {
public:
    virtual ~Backend()=default;
    // A future qualified backend must check authorization at entry AND output boundary.
    virtual bool execute(const Command& c,const std::atomic<bool>& cancellation)=0;
    // Called by WORKER after execute returns, never by competing supervisor.
    virtual bool stop()=0;
};
class Mailbox final {
public:
    Mailbox()=default;
    Mailbox(const Mailbox&)=delete;
    Mailbox& operator=(const Mailbox&)=delete;
    // Supervisor only; returns zero on rejection. No queue.
    std::uint32_t submit(const Command& command);
    // Supervisor only. Requests abort; cannot interrupt a blocked native call.
    bool cancel(std::uint32_t ticket);
    // Worker only, on an independently scheduled persistent task in future.
    // Returns true if a request was consumed. Never submits additional motions.
    bool worker_once(Backend& backend);
    // Supervisor only. Poll after actual worker return + stop attempt.
    std::optional<Completion> collect(std::uint32_t ticket);
    // True only when no request/worker/unclean stop remains. Must also share the
    // same serialized lifecycle owner as driver authorization; not a lease itself.
    bool quiescent() const;
private:
    enum class State : std::uint32_t { idle,pending,running,done,poisoned };
    std::atomic<State> state_{State::idle};
    std::atomic<bool> cancel_{false};
    Command command_{};
    Completion completion_{};
    std::uint32_t generation_=0; // supervisor owns writes; published with pending
};
// Single-supervisor policy: output owner cannot transfer while a worker is outstanding.
// Mechanism service/cancellation are cooperative, not an independent hardware watchdog.
class Service {
public:
    virtual ~Service()=default;
    virtual bool auton_enabled()=0;
    virtual bool service_mechanisms(std::uint32_t now)=0;
    virtual bool stop_mechanisms()=0;
};
enum class State { idle, active, draining, complete, fault };
enum class Reason { none, invalid_request, mode, mechanism, deadline, gap, cancelled, backend, stop };
class Supervisor final {
public:
    Supervisor(Mailbox& box,Service& service):box_(box),service_(service){}
    bool start(Command c,std::uint32_t now);
    void tick(std::uint32_t now);
    void cancel();
    State state()const{return state_;}
    Reason reason()const{return reason_;}
    bool can_release_drive()const{return box_.quiescent()&&(state_==State::idle||state_==State::complete);}
    // Completion means returned, not arrival. Transit is never a scoring arrival.
    bool candidate_arrival(Pose p)const;
    bool mechanism_stop_ack()const{return mechanism_stop_ack_;}
private:
    void abort(Reason reason);
    Mailbox& box_; Service& service_; Command command_{};
    std::uint32_t ticket_=0,start_=0,last_=0;
    State state_=State::idle;Reason reason_=Reason::none;
    bool mechanism_stop_ack_=true;
};
}
