#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>
namespace robot::diagnostics {
// Atomic words avoid a C++ data race on a seqlock payload. One serialized writer,
// one bounded read attempt; no locks, retries, allocation, device I/O or printing.
template<class T> class Mailbox {
    static_assert(std::is_trivially_copyable_v<T> && sizeof(T)%4==0);
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
    std::atomic<std::uint32_t> sequence{0};
    std::array<std::atomic<std::uint32_t>,sizeof(T)/4> words{};
public:
    void publish(const T& value) noexcept {
        std::array<std::uint32_t,sizeof(T)/4> copy{};
        std::memcpy(copy.data(),&value,sizeof(T));
        sequence.fetch_add(1);
        for(unsigned i=0;i<words.size();++i)words[i].store(copy[i]);
        sequence.fetch_add(1);
    }
    bool read(T& value) const noexcept {
        const auto before=sequence.load();if(!before||(before&1))return false;
        std::array<std::uint32_t,sizeof(T)/4> copy{};
        for(unsigned i=0;i<words.size();++i)copy[i]=words[i].load();
        if(sequence.load()!=before)return false;
        std::memcpy(static_cast<void*>(&value),copy.data(),sizeof(T));return true;
    }
};
struct Frame {
    const char* stage="unknown";
    const char* input_stage="not_sampled";
    unsigned ms=0, loop_us=0, period_ms=0, fault=0, valid=0;
    int raw_y=0,raw_x=0,forward=0,turn=0,mix_l=0,mix_r=0;
    int baseline_l=0,baseline_r=0,hh_l=0,hh_r=0,request_l=0,request_r=0;
    int active=0,coast=0,hh_engaged=0,correction=0,at_valid=0,at_rate_valid=0;
    int bench_safe=0,bench_held=0;
    unsigned native_state=0,native_fault=0,native_elapsed=0;
    unsigned native_reason=0,native_block_faults=0,native_settle_ms=0,native_pid_samples=0;
    int native_block_port=0,native_block_errno=0,native_settled=0;
    double native_error=0,native_heading_error=0,native_x=0,native_y=0,native_heading=0;
    float native_lat_error=0,native_lat_p=0,native_lat_i=0,native_lat_d=0,native_lat_raw=0;
    float native_ang_error=0,native_ang_p=0,native_ang_i=0,native_ang_d=0,native_ang_raw=0;
    int recovery_state=0,recovery_owns=0,recovery_proposed=0,recovery_arm=0;
    int controller=-999,stop_a=-999,input_error=0,y_button=-999,buttons_valid=0;
    int l1=0,l2=0,down=0,r1=0,b=0,x_button=0;
    int mech_initialized=0,mech_session=0,lift_mode=0,lift_result=0,claw_known=0,claw_open=0,mech_fault=0,preset_accepted=0,zero_ack=0;
    double p16_deg=0;
    double target=0,error=0,rate=0,x=0,y=0,heading=0,pitch=0,roll=0,pitch_rate=0,roll_rate=0;
};
struct Command { unsigned ms=0; int mv=0,result=0,error=0; };
void publish(const Frame&) noexcept;
// Called under the EXISTING OutputLock after each existing group write; index 0=L,1=R.
void command(unsigned side,int mv,int result,int error) noexcept;
void start(); // creates only a read-only observer, never a motor/controller handle
}
