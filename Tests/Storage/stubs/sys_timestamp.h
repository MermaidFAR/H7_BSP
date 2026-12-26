#pragma once
#include "cmsis_os2.h"
inline uint64_t SYS_Timestamp_Get_Microsecond()
{
    return Now;
}
