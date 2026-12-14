#pragma once
#include <atomic>
#include <cstdint>
namespace robot::integration {
// Boot-lifetime latch. All output adapters share one lock. The watchdog can
// revoke permission without acquiring it; zero writes retry after contention.
// A blocked API call cannot be interrupted by this software interlock.
class OutputInterlock final {
public:
    enum class Fault : unsigned { none, heartbeat, deadline, runtime, write, worker };
    static constexpr std::uint32_t heartbeat_limit_ms=100;
    bool arm(std::uint32_t now) {
        if(armed_.load()||fault()!=Fault::none)return false;
        beat_.store(now);armed_.store(true,std::memory_order_release);return true;
    }
    void heartbeat(std::uint32_t now){beat_.store(now,std::memory_order_release);}
    void trip(Fault f){if(f==Fault::none)return;auto old=Fault::none;fault_.compare_exchange_strong(old,f);}
    Fault fault()const{return fault_.load(std::memory_order_acquire);}
    bool armed()const{return armed_.load(std::memory_order_acquire);}
    bool permitted()const{return armed()&&fault()==Fault::none;}
    void deadline(std::uint32_t now,std::uint32_t budget){
        due_.store(now+budget,std::memory_order_release);deadline_active_.store(true,std::memory_order_release);
    }
    void clear_deadline(){deadline_active_.store(false,std::memory_order_release);}
    void monitor(std::uint32_t now){
        if(!armed())return;
        // Clock may be sampled before a newer heartbeat was published.
        const auto age=now-beat_.load(std::memory_order_acquire);
        if(age>=heartbeat_limit_ms&&age<0x80000000u)trip(Fault::heartbeat);
        if(deadline_active_.load(std::memory_order_acquire)){
            const auto due=due_.load(std::memory_order_acquire);
            if(now-due<0x80000000u&&deadline_active_.load(std::memory_order_acquire)&&due==due_.load(std::memory_order_acquire))trip(Fault::deadline);
        }
    }
    // Output ownership is distinct from this short bus-write lock. No other
    // task may issue unwrapped actuator writes. Retry contention cooperatively.
    bool try_lock(){return !busy_.test_and_set(std::memory_order_acquire);}
    void unlock(){busy_.clear(std::memory_order_release);}
private:
    std::atomic<bool> armed_{false};
    std::atomic<std::uint32_t> beat_{0},due_{0};
    std::atomic<bool> deadline_active_{false};
    std::atomic<Fault> fault_{Fault::none};
    std::atomic_flag busy_=ATOMIC_FLAG_INIT;
};
class OutputLock final {
public:
    explicit OutputLock(OutputInterlock& g):g_(g),locked_(g_.try_lock()){}
    ~OutputLock(){if(locked_)g_.unlock();}
    OutputLock(const OutputLock&)=delete;OutputLock& operator=(const OutputLock&)=delete;
    explicit operator bool()const{return locked_;}
private:OutputInterlock& g_;bool locked_;
};
}
