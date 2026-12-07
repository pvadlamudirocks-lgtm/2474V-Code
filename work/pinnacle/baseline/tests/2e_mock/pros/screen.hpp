#pragma once
#include <cstdint>
namespace pros {enum text_format_e_t {E_TEXT_MEDIUM};namespace screen {inline int prints=0;template<class... Args> void print(text_format_e_t,std::int16_t,const char*,Args...){++prints;}}}
