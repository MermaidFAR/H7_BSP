/**
 * @file sys_timestamp.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 时间计算相关支持库
 * @version 0.1
 * @date 2025-08-16 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#include "sys_timestamp.h"
#include "sys_critical.h"

Class_Timestamp SYS_Timestamp;

/** @brief 绑定 32 位 TIM5。1 MHz 计数，ARR + 1 等于一小时的微秒数。 */
void Class_Timestamp::Init(TIM_HandleTypeDef *htim)
{
    TIM_Handler = htim;
}

/**
 * @brief TIM定时器回调函数, 每3600s调用一次
 *
 */
void Class_Timestamp::TIM_3600s_PeriodElapsedCallback()
{
    TIM_Overflow_Count++;
}

/**
 * @brief 计算当前时间戳, 单位微秒
 *
 * @return uint64_t 当前时间戳
 */
uint64_t Class_Timestamp::Calculate_Timestamp() const
{
    // CNT 与更新标志会随硬件变化，必须在同一临界区内判定回绕并按需重读。
    const uint32_t primask = SYS_Enter_Critical();
    uint32_t overflow = TIM_Overflow_Count;
    uint32_t counter = TIM_Handler->Instance->CNT;
    if (__HAL_TIM_GET_FLAG(TIM_Handler, TIM_FLAG_UPDATE) != RESET)
    {
        counter = TIM_Handler->Instance->CNT;
        overflow++;
    }
    SYS_Exit_Critical(primask);
    return (uint64_t) overflow * TIM_PERIOD_US + counter;
}

extern "C" uint64_t SYS_Timestamp_Get_Microsecond(void)
{
    return SYS_Timestamp.Get_Now_Microsecond();
}

static void Delay_Us(uint64_t duration_us)
{
    const uint64_t start_us = SYS_Timestamp_Get_Microsecond();
    while (SYS_Timestamp_Get_Microsecond() - start_us < duration_us)
    {
    }
}

void Namespace_SYS_Timestamp::Delay_Second(uint32_t second)
{
    Delay_Us((uint64_t) second * 1000000ULL);
}

void Namespace_SYS_Timestamp::Delay_Millisecond(uint32_t millisecond)
{
    Delay_Us((uint64_t) millisecond * 1000ULL);
}

void Namespace_SYS_Timestamp::Delay_Microsecond(uint32_t microsecond)
{
    Delay_Us(microsecond);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
