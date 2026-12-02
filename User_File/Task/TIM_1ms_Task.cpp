/**
 * @file TIM_1ms_Task.cpp
 * @author zzm
 * @brief 定时器回调分发器, 按周期调度各模块的周期处理函数
 * @version 1.0
 * @date 2026-06-06 1.0 接入 W25Q64JV 自动轮询超时检测
 *
 * @details
 * 通过固定回调表分发各周期的后台处理。
 *   - 1 ms 处理 W25Q64JV 超时检测、按键扫描、BMI088 SPI 服务和 UART 恢复。
 *   - 10 ms 刷新 WS2812 灯效并处理 ADC 采样。
 *   - 50 ms 处理按键消抖。
 *   - 128 ms 处理 BMI088 温度读取与加热温控。
 */

#include "alg_pulse.h"
#include "bsp_adc.h"
#include "bsp_bmi088.h"
#include "bsp_key.h"
#include "bsp_uart.h"
#include "bsp_w25q64jv.h"
#include "bsp_ws2812.h"
#include "user_task.h"

/**
 * @brief W25Q64JV 自动轮询超时检测回调 (1ms)
 *
 * @note  检测 OSPI 硬件自动轮询是否超时, 防止 Busy_Flag 永久锁死
 * @note  extern "C" 链路: TIM1msTask → Pulse_Dispatch → 本函数 → BSP_W25Q64JV.TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback()
 */
extern "C"
{
    void W25Q64JV_AutoPolling_Callback(void)
    {
        BSP_W25Q64JV.TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback();
    }
}

static const PulseEntry_t TIM_1ms_Callback_Table[] = {
    {1, W25Q64JV_AutoPolling_Callback},
    {1, BSP_Key_TIM_1ms_Process_PeriodElapsedCallback},
    {1, BMI088_TIM_1ms_Service_PeriodElapsedCallback},
    {1, UART_TIM_1ms_Recover_PeriodElapsedCallback},
    {10, BSP_WS2812_TIM_10ms_Write_PeriodElapsedCallback},
    {10, ADC_TIM_10ms_PeriodElapsedCallback},
    {50, BSP_Key_TIM_50ms_Process_PeriodElapsedCallback},
    {128, BMI088_TIM_128ms_Calculate_PeriodElapsedCallback},
};

/**
 * @brief 1ms 定时器任务入口 (RTOS 线程)
 *
 * @note  每 1ms 执行一次, 通过固定回调表分发给各周期回调
 * @note  使用 osDelayUntil 按绝对节拍延时; 若发生超期则重排下一次截止点，避免突发连发
 */
extern "C" void TIM1msTask(void *argument)
{
    (void) argument;

    const uint32_t period_ticks = 1U;
    uint32_t next_wake_tick = osKernelGetTickCount();
    uint32_t pulse_tick_ms = 0U;

    for (;;)
    {
        Pulse_Dispatch(TIM_1ms_Callback_Table,
                       sizeof(TIM_1ms_Callback_Table) / sizeof(TIM_1ms_Callback_Table[0]),
                       pulse_tick_ms);
        pulse_tick_ms++;

        next_wake_tick += period_ticks;
        const uint32_t now_tick = osKernelGetTickCount();
        if ((int32_t) (now_tick - next_wake_tick) >= 0)
        {
            next_wake_tick = now_tick + period_ticks;
        }
        osDelayUntil(next_wake_tick);
    }
}
