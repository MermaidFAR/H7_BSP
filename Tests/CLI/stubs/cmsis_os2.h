/** @file cmsis_os2.h @author zzm @brief Run a bounded number of real control ticks. */
#ifndef CLI_CMSIS_OS2_H
#define CLI_CMSIS_OS2_H
#include "../../VirtualFAT/stubs/cmsis_os2.h"
enum { osFlagsWaitAny, osWaitForever };
struct End_Ticks {};
inline unsigned Ticks;
inline int osDelayUntil(uint32_t deadline)
{
    const uint32_t delta = deadline - osKernelGetTickCount();
    Now += (uint64_t) delta * 1000U;
    return osOK;
}
inline void osThreadFlagsWait(unsigned, unsigned, unsigned)
{
    if (!Ticks) throw End_Ticks{};
    --Ticks;
    Now += 1000;
}
#endif
