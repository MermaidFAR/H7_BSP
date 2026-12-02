#pragma once
#include <cstdint>
inline uint64_t test_now_us = 10000;
struct TestClock
{
    uint64_t Get_Now_Microsecond() const { return test_now_us; }
    uint64_t Get_Current_Timestamp() const { return test_now_us; }
};
inline TestClock SYS_Timestamp;
