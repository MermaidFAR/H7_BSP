#pragma once
#include <stdint.h>
typedef void *osThreadId_t;
enum
{
    osOK = 0
};
extern uint64_t Now;
inline osThreadId_t osThreadGetId()
{
    static thread_local int id;
    return &id;
}
inline uint32_t osKernelGetTickCount()
{
    return (uint32_t) (Now / 1000U);
}
inline uint32_t osKernelGetTickFreq()
{
    return 1000U;
}
inline int osDelay(uint32_t ticks)
{
    Now += ticks * 1000U;
    return osOK;
}
