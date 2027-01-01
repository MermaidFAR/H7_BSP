/**
 * @file    TIM_1ms_Task.cpp
 * @author  zzm
 * @brief   1 ms 周期任务分发器（用户只需向上方周期表追加回调）
 */

#include "alg_pulse.h"
#include "bsp_adc.h"
#include "bsp_bmi088.h"
#include "bsp_key.h"
#include "bsp_uart.h"
#include "bsp_w25q64jv.h"
#include "bsp_ws2812.h"
#include "user_task.h"

/* User periodic table -------------------------------------------------------*/

// [1] 在此追加用户慢速周期回调（单位 ms），例如按键交互、遥控心跳、低频业务轮询；
//     勿放阻塞或长耗时运算。示例：{10, User_10ms_Callback},
static const PulseEntry_t User_1ms_Callback_Table[] = {
    {0, nullptr},
};

/* Private function declarations ---------------------------------------------*/

static void TIM_1ms_Run_Board_Services(uint32_t tick_ms);
static void TIM_1ms_Run_User_Services(uint32_t tick_ms);
static void TIM_1ms_Wait_Next_Tick(uint32_t *next_wake_tick);

/* Task entry ----------------------------------------------------------------*/

extern "C" void TIM1msTask(void *argument)
{
    (void) argument;

    uint32_t next_wake_tick = osKernelGetTickCount();
    uint32_t pulse_tick_ms = 0U;

    for (;;)
    {
        // 框架保底：Flash 超时、按键、BMI088 维护/温控、UART 恢复、WS2812、ADC 采样。
        TIM_1ms_Run_Board_Services(pulse_tick_ms);

        // [2] 执行上方 User_1ms_Callback_Table 中注册的用户周期回调。
        TIM_1ms_Run_User_Services(pulse_tick_ms);

        pulse_tick_ms++;
        TIM_1ms_Wait_Next_Tick(&next_wake_tick);
    }
}

/* ==================== 框架内部辅助实现（一般无需修改） ==================== */

extern "C"
{
    void W25Q64JV_AutoPolling_Callback(void)
    {
        BSP_W25Q64JV.TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback();
    }
}

static const PulseEntry_t Board_1ms_Callback_Table[] = {
    {1, W25Q64JV_AutoPolling_Callback},
    {1, BSP_Key_TIM_1ms_Process_PeriodElapsedCallback},
    {1, BMI088_TIM_1ms_Service_PeriodElapsedCallback},
    {1, UART_TIM_1ms_Recover_PeriodElapsedCallback},
    {10, BSP_WS2812_TIM_10ms_Write_PeriodElapsedCallback},
    {10, ADC_TIM_10ms_PeriodElapsedCallback},
    {50, BSP_Key_TIM_50ms_Process_PeriodElapsedCallback},
    {128, BMI088_TIM_128ms_Calculate_PeriodElapsedCallback},
};

static void TIM_1ms_Run_Board_Services(uint32_t tick_ms)
{
    Pulse_Dispatch(Board_1ms_Callback_Table,
                   sizeof(Board_1ms_Callback_Table) / sizeof(Board_1ms_Callback_Table[0]),
                   tick_ms);
}

static void TIM_1ms_Run_User_Services(uint32_t tick_ms)
{
    const size_t count = sizeof(User_1ms_Callback_Table) / sizeof(User_1ms_Callback_Table[0]);
    for (size_t i = 0; i < count; ++i)
    {
        if (User_1ms_Callback_Table[i].period_ms != 0U &&
            User_1ms_Callback_Table[i].callback != nullptr)
        {
            Pulse_Dispatch(&User_1ms_Callback_Table[i], 1U, tick_ms);
        }
    }
}

static void TIM_1ms_Wait_Next_Tick(uint32_t *next_wake_tick)
{
    const uint32_t period_ticks = 1U;
    *next_wake_tick += period_ticks;
    const uint32_t now_tick = osKernelGetTickCount();
    if ((int32_t) (now_tick - *next_wake_tick) >= 0)
    {
        *next_wake_tick = now_tick + period_ticks;
    }
    osDelayUntil(*next_wake_tick);
}
