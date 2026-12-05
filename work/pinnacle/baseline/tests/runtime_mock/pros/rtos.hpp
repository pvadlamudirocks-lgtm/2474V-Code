#pragma once
#include <cstdint>
namespace pros {
inline std::uint32_t clock_ms=2000;
inline std::uint32_t millis(){return clock_ms;}
struct StopMockLoop{};
inline int task_creations=0,delays=0;
inline void(*task_fn)(void*)=nullptr;inline void* task_arg=nullptr;
inline void delay(std::uint32_t t){clock_ms+=t;if(++delays>=1)throw StopMockLoop{};}
class Task {public:Task(void(*f)(void*),void* p,const char*){++task_creations;task_fn=f;task_arg=p;}};
}
