#pragma once
#include <stdint.h>

extern uint64_t test_time_us;

struct Test_Flash_Clock
{
    uint64_t Get_Current_Timestamp() const { return test_time_us; }
};

inline Test_Flash_Clock SYS_Timestamp;
namespace Namespace_SYS_Timestamp
{
    inline void Delay_Microsecond(uint32_t delay) { test_time_us += delay; }
}
