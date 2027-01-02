#pragma once
#include <stdint.h>
#ifndef __DMB
#define __DMB() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#endif
static inline uint32_t SYS_Enter_Critical()
{
    return 0U;
}
static inline void SYS_Exit_Critical(uint32_t)
{
}
