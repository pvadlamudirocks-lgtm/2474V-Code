#include "telemetry_queue.hpp"
#include <cstdarg>
namespace telemetry {void initialize(){}Stats stats(){return {};}int printf(const char* f,...){va_list a;va_start(a,f);const int n=std::vprintf(f,a);va_end(a);return n;}}
