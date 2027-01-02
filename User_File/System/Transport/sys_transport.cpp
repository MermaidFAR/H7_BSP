/**
 * @file    sys_transport.cpp
 * @author  zzm
 * @brief   USB 启动、命令处理与遥测分频
 */

#include "sys_transport.h"
#include "bsp_bmi088.h"
#include "bsp_usb.h"
#include "erictool.h"
#ifndef H7_DISABLE_CLI
#include "sys_cli.h"
#endif
#include "sys_param.h"
#include "sys_storage.h"

Class_Sys_Transport SYS_Transport;

void Class_Sys_Transport::Init()
{
    const Struct_BMI088_Euler_Telemetry &euler = BSP_BMI088.Get_Euler_Telemetry();
    const volatile float *const imu_channels[] = {
        &euler.Yaw_rad,
        &euler.Pitch_rad,
        &euler.Roll_rad,
    };

    Ticks = 0U;
#ifndef H7_DISABLE_CLI
    if (Sys_CLI_Init())
    {
        USB_CLI_Set_Rx_Callback(Sys_CLI_Feed_Rx);
    }
#endif
    USB_Device_Start();
    EricTool_USB.Set_Data(imu_channels, sizeof(imu_channels) / sizeof(imu_channels[0]));
}

void Class_Sys_Transport::Service()
{
#ifndef H7_DISABLE_CLI
    Sys_CLI_Process();
#endif
    float divider = 1.0f;
    if (Sys_Storage_Is_Ready())
    {
        Sys_Param_Get_By_Name("eric.div_ticks", &divider);
    }
    if (++Ticks >= (uint32_t) divider)
    {
        Ticks = 0U;
        EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback();
    }
}
