#pragma once
#include "pros/rtos.hpp"
#include <string>
namespace pros {using task_t=void*;namespace c {inline thread_local task_t current_task=reinterpret_cast<task_t>(1);inline task_t task_get_current(){return current_task;}}}
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_DEFAULT 8192
namespace pros::c {inline bool fail_task_create=false;
inline pros::task_t task_create(void(*fn)(void*),void* arg,std::uint32_t,std::uint16_t,const char* name){
    if(fail_task_create)return nullptr;
    if(std::string(name)=="Valkyrie watchdog"){try{fn(arg);}catch(const pros::StopMockLoop&){} }
    return reinterpret_cast<pros::task_t>(3);
}}
