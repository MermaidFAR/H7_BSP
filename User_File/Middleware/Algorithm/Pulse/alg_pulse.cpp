/**
 * @file    alg_pulse.cpp
 * @author  zzm
 * @brief   周期分频回调调度器实现
 */

#include "alg_pulse.h"

void Pulse_Dispatch(const PulseEntry_t *entries, size_t entry_count, uint32_t tick_ms)
{
    if (entries == nullptr)
    {
        return;
    }
    for (size_t index = 0; index < entry_count; index++)
    {
        const PulseEntry_t *entry = &entries[index];
        if (entry->period_ms != 0U && entry->callback != nullptr && tick_ms % entry->period_ms == 0U)
        {
            entry->callback();
        }
    }
}
