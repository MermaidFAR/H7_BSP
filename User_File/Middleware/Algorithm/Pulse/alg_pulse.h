/**
 * @file    alg_pulse.h
 * @author  zzm
 * @brief   周期分频回调调度器接口
 */

#ifndef ALG_PULSE_H
#define ALG_PULSE_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct
    {
        uint16_t period_ms;
        void (*callback)(void);
    } PulseEntry_t;

    /** @brief 按表序执行本拍到期的回调。周期为 0 或回调为空时跳过该项。 */
    void Pulse_Dispatch(const PulseEntry_t *entries, size_t entry_count, uint32_t tick_ms);

#ifdef __cplusplus
}
#endif

#endif /* ALG_PULSE_H */
