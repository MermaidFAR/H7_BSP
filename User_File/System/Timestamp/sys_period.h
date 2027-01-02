/**
 * @file    sys_period.h
 * @author  zzm
 * @brief   任务绝对周期等待，逾期后从当前节拍重排
 */

#ifndef SYS_PERIOD_H
#define SYS_PERIOD_H

#include "cmsis_os2.h"

class Class_Sys_Period
{
  public:
    void Init(uint32_t period_ms)
    {
        Period_Ticks = (uint32_t) (((uint64_t) osKernelGetTickFreq() * period_ms + 999U) / 1000U);
        if (Period_Ticks == 0U)
        {
            Period_Ticks = 1U;
        }
        Deadline = osKernelGetTickCount();
    }

    void Wait()
    {
        Deadline += Period_Ticks;
        const uint32_t now = osKernelGetTickCount();
        if ((int32_t) (now - Deadline) >= 0)
        {
            Deadline = now + Period_Ticks;
        }
        osDelayUntil(Deadline);
    }

  private:
    uint32_t Period_Ticks = 1U;
    uint32_t Deadline = 0U;
};

#endif /* SYS_PERIOD_H */
