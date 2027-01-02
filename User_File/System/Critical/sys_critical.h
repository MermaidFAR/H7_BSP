/**
 * @file    sys_critical.h
 * @author  zzm
 * @brief   基于 PRIMASK 的可嵌套全局临界区原语
 */

#ifndef SYS_CRITICAL_H
#define SYS_CRITICAL_H

#include "stm32h7xx.h"

/**
 * @brief 进入全局临界区并保存原 PRIMASK，允许任务与 ISR 嵌套使用。
 * @note  临界区内保持极短操作，禁止调用 RTOS API 或阻塞等待。
 */
static inline uint32_t SYS_Enter_Critical(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return primask;
}

/** @brief 退出全局临界区并恢复进入时的 PRIMASK 状态。 */
static inline void SYS_Exit_Critical(uint32_t primask)
{
    __DMB();
    __set_PRIMASK(primask);
}

#include "sys_atomic_copy.h"

#endif
