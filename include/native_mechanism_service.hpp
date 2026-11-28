#pragma once
#include "native_motion.hpp"
#include "mechanisms.hpp"
namespace robot::navigation {
// Same persistent supervisor owns this service and all mechanism calls. Borrowed
// references only; initialize/begin remain the responsibility of the future lifecycle.
class MechanismService final:public Service {
public:
    MechanismService(mechanisms::Mechanisms& mechanisms,mechanisms::Hardware& hardware):mechanisms_(mechanisms),hardware_(hardware){}
    bool auton_enabled()override{return hardware_.mode()==mechanisms::Mode::autonomous;}
    bool service_mechanisms(std::uint32_t now)override{return mechanisms_.auton_tick(now);}
    bool stop_mechanisms()override{return mechanisms_.stop();}
private:
    mechanisms::Mechanisms& mechanisms_;mechanisms::Hardware& hardware_;
};
}
