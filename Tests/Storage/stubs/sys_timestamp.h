#pragma once
#include "cmsis_os2.h"
inline uint64_t SYS_Timestamp_Get_Microsecond()
{
    return Now;
}
struct Test_Timestamp
{
    uint64_t Get_Now_Microsecond() const { return Now; }
    uint64_t Get_Current_Timestamp() const { return Now; }
};
inline Test_Timestamp SYS_Timestamp;
