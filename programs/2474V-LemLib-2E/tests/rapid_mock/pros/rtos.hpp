#pragma once
#include <cstdint>
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_DEFAULT 8192
namespace pros {using task_t=void*;inline bool fail_take=false;class Mutex{public:bool take(unsigned){return !fail_take;}void give(){}};class Task{public:Task(void(*)(void*),void*,int,int,const char*){} explicit operator task_t(){return reinterpret_cast<void*>(1);}};inline unsigned millis(){return 0;}inline void delay(unsigned){}}
