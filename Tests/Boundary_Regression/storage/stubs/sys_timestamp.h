#pragma once
#include <stdint.h>

extern uint64_t test_time_us;

inline uint64_t SYS_Timestamp_Get_Microsecond() { return test_time_us; }

namespace Namespace_SYS_Timestamp
{
    inline void Delay_Microsecond(uint32_t delay) { test_time_us += delay; }
}
