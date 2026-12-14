#pragma once
#include "pros/rtos.hpp"
namespace pros {using task_t=void*;namespace c {inline thread_local task_t current_task=reinterpret_cast<task_t>(1);inline task_t task_get_current(){return current_task;}}}
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_DEFAULT 8192
namespace pros::c {inline pros::task_t task_create(void(*)(void*),void*,std::uint32_t,std::uint16_t,const char*){return reinterpret_cast<pros::task_t>(3);}}
