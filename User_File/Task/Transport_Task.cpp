/**
 * @file    Transport_Task.cpp
 * @brief   传输任务 —— USB 初始化、CLI 与遥测输出
 * @author  zzm
 * @version 1.2
 * @date    2026-07-11 1.2 移除未使用的 PID tuner
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_bmi088.h"
#include "erictool.h"
#include "bsp_usb.h"
#include "user_task.h"

#include "sys_cli.h"
#include "sys_param.h"
#include "sys_storage.h"

extern "C" void Transport_Task(void *)
{
    const Struct_BMI088_Euler_Telemetry &euler = BSP_BMI088.Get_Euler_Telemetry();
    const volatile float *const imu_channels[] = {
        &euler.Yaw_rad,
        &euler.Pitch_rad,
        &euler.Roll_rad,
    };

    if (Sys_CLI_Init())
    {
        USB_CLI_Set_Rx_Callback(Sys_CLI_Feed_Rx);
    }
    USB_Device_Start();
    EricTool_USB.Set_Data(imu_channels, sizeof(imu_channels) / sizeof(imu_channels[0]));
    // CLI 每轮服务，遥测按注册参数分频。BMI088 通道值最多每 5 ms 刷新一次。
    uint32_t ticks = 0;
    for (;;)
    {
        Sys_CLI_Process();
        float divider = 1.0f;
        if (Sys_Storage_Is_Ready())
        {
            Sys_Param_Get_By_Name("eric.div_ticks", &divider);
        }
        if (++ticks >= (uint32_t) divider)
        {
            ticks = 0;
            EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback();
        }
        osDelay(1);
    }
}
