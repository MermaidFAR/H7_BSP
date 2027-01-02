/**
 * @file    TIM_1ms_Task.cpp
 * @author  zzm
 * @brief   1 ms 后台任务，板载服务和应用回调共用下方周期表
 */

#include "alg_pulse.h"
#include "bsp_adc.h"
#include "bsp_bmi088.h"
#include "bsp_key.h"
#include "bsp_uart.h"
#include "bsp_w25q64jv.h"
#include "bsp_ws2812.h"
#include "sys_period.h"
#include "user_task.h"

extern "C" void W25Q64JV_AutoPolling_Callback(void)
{
    BSP_W25Q64JV.TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback();
}

// 每行填写 {周期 ms, 回调函数}。从第 0 拍开始，同拍按表中顺序执行，周期为 0 时跳过。
// 可直接调整、替换或追加回调。回调内避免阻塞，调整板载周期时同步核对驱动时序。
static const PulseEntry_t TIM_1ms_Callback_Table[] = {
    {1, W25Q64JV_AutoPolling_Callback},                       // Flash 自动轮询超时
    {1, BSP_Key_TIM_1ms_Process_PeriodElapsedCallback},       // 按键边沿
    {1, BMI088_TIM_1ms_Service_PeriodElapsedCallback},        // IMU 传输维护
    {1, UART_TIM_1ms_Recover_PeriodElapsedCallback},          // 串口接收恢复

    {10, BSP_WS2812_TIM_10ms_Write_PeriodElapsedCallback},    // 灯带刷新
    {10, ADC_TIM_10ms_PeriodElapsedCallback},                 // 电压采样
    {50, BSP_Key_TIM_50ms_Process_PeriodElapsedCallback},     // 按键电平采样
    {128, BMI088_TIM_128ms_Calculate_PeriodElapsedCallback},  // 温控 PID 的步长为 0.128 s

    // {5, User_5ms_Callback},
    // {20, User_20ms_Callback},
};

extern "C" void TIM1msTask(void *argument)
{
    (void) argument;
    Class_Sys_Period period;
    period.Init(1U);
    uint32_t tick_ms = 0U;
    const size_t count = sizeof(TIM_1ms_Callback_Table) / sizeof(TIM_1ms_Callback_Table[0]);

    for (;;)
    {
        Pulse_Dispatch(TIM_1ms_Callback_Table, count, tick_ms);
        ++tick_ms;
        period.Wait();
    }
}
