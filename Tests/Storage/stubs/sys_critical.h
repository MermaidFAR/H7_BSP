#pragma once
#include <stdint.h>
static inline uint32_t SYS_Enter_Critical()
{
    return 0U;
}
static inline void SYS_Exit_Critical(uint32_t)
{
}
