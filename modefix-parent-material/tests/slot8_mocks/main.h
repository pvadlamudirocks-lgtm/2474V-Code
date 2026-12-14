#pragma once
#include "pros/misc.hpp"
namespace sim {inline void(*service)(void*)=nullptr;}
namespace pros {
using task_t=void*;
struct Task {Task(void(*fn)(void*),void*,const char*){sim::service=fn;}operator task_t()const{return reinterpret_cast<void*>(1);}};
}
