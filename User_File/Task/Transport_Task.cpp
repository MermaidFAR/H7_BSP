/**
 * @file    Transport_Task.cpp
 * @author  zzm
 * @brief   通信与遥测任务（上简下详：上位机通信与通道配置写在顶部）
 */

#include "bsp_bmi088.h"
#include "bsp_usb.h"
#include "erictool.h"
#include "sys_cli.h"
#include "sys_param.h"
#include "sys_storage.h"
#include "user_task.h"

/* Private function declarations ---------------------------------------------*/

static void Transport_Boot_Init(void);
static void Transport_Service_1ms(uint32_t *ticks);

/* Task entry ----------------------------------------------------------------*/

extern "C" void Transport_Task(void *argument)
{
    (void) argument;

    // 框架保底：初始化 CLI、启动 USB 复合设备并绑定默认 IMU 欧拉角遥测通道。
    Transport_Boot_Init();

    // [1] 可在此替换 EricTool 遥测通道，或绑定上位机/视觉/裁判系统串口回调：
    //     EricTool_USB.Set_Data(my_channels, count);
    //     UART_Init(&huart1, My_Host_Rx_Callback);

    uint32_t ticks = 0U;
    for (;;)
    {
        // 框架保底：处理 CDC1/RTT 命令行，并按 eric.div_ticks 参数分频发送遥测。
        Transport_Service_1ms(&ticks);

        // [2] 在此执行自定义上位机通信协议发送、解包或心跳维护。
        osDelay(1U);
    }
}

/* ==================== 框架内部辅助实现（一般无需修改） ==================== */

static void Transport_Boot_Init(void)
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
}

static void Transport_Service_1ms(uint32_t *ticks)
{
    // CLI 每轮服务，遥测按注册参数分频。BMI088 通道值最多每 5 ms 刷新一次。
    Sys_CLI_Process();
    float divider = 1.0f;
    if (Sys_Storage_Is_Ready())
    {
        Sys_Param_Get_By_Name("eric.div_ticks", &divider);
    }
    if (++(*ticks) >= (uint32_t) divider)
    {
        *ticks = 0U;
        EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback();
    }
}
