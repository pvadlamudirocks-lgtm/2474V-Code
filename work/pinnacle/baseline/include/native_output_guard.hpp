#pragma once
#include "native_motion.hpp"
#include <atomic>
#include <cstdint>
#include <initializer_list>

namespace robot::navigation {
// Exclusive native worker contract. The real implementation must check the
// actual task identity + lease, device health, and each motor write result.
// Ownership stays with the worker through stop, even on cancellation/disable.
enum class Side { left, right };
enum class OutputFault { none, entry, owner, mode, cancelled, deadline, health,
                         numeric, write, stop, unsupported };
class OutputEnvironment {
public:
    virtual ~OutputEnvironment()=default;
    virtual bool owns_output()=0;
    virtual std::uint32_t now_ms()=0;
    virtual bool autonomous_enabled()=0;
    virtual bool healthy()=0;
    virtual bool move(Side side,int command)=0; // native -127..127 scale
    virtual bool zero(Side side)=0; // independent explicit zero-voltage write
};
// One worker, one command, no concurrent calls. Only cancellation may be
// changed by the supervisor. Lifetime must extend through native return.
class NativeOutputGuard final {
public:
    NativeOutputGuard(Command command, const std::atomic<bool>& cancelled,
                      OutputEnvironment& env, std::uint32_t submitted_ms);
    NativeOutputGuard(const NativeOutputGuard&)=delete;
    NativeOutputGuard& operator=(const NativeOutputGuard&)=delete;
    bool enter(Kind kind,float max_speed,int timeout_ms,bool async);
    bool check();
    bool numbers(std::initializer_list<double> values);
    bool pair(double left,double right);
    void reject(OutputFault why);
    bool finish();
    bool complete_clean()const{return finished_&&fault_==OutputFault::none&&stop_confirmed_;}
    bool stop_confirmed()const{return stop_confirmed_;}
    OutputFault fault()const{return fault_;}
    int cap()const{return command_.max_speed;}
    // Identity check used before exposing the bound guard to source hooks.
    bool owner_current(){return env_.owns_output();}
private:
    bool allowed(bool check_health);
    bool stop_pair();
    Command command_;const std::atomic<bool>& cancelled_;OutputEnvironment& env_;
    std::uint32_t submitted_;bool entered_=false,finished_=false,stop_confirmed_=false;
    OutputFault fault_=OutputFault::none;
};
// Source-overlay hook registration. These calls are for the exclusive worker
// only; no live runtime binds one in this release. Persistent object lifetime
// and no concurrent raw native calls are mandatory. Binding is not a lease.
bool bind_native_output(NativeOutputGuard& guard);
bool unbind_native_output(NativeOutputGuard& guard);
NativeOutputGuard* active_native_output();
}
