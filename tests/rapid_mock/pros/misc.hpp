#pragma once
// Host-only producer fixture. The writer Task is not executed in this test;
// provide competition API definitions added by the existing replay implementation.
namespace pros::competition {
inline bool is_disabled(){return false;}
inline bool is_autonomous(){return false;}
}
