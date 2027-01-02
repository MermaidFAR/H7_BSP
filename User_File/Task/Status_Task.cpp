/**
 * @file    Status_Task.cpp
 * @author  zzm
 * @brief   每 50 ms 汇总设备健康和性能统计，更新健康快照、故障事件与声光指示
 */

#include "sys_period.h"
#include "sys_status.h"
#include "user_task.h"

extern "C" void Status_Task(void *argument)
{
    (void) argument;

    SYS_Status.Init();
    Class_Sys_Period period;
    period.Init(SYS_HEALTH_PERIOD_MS);

    // [1] 注册外部设备健康探针（电机在 Init() 内已自动注册，此处可接遥控器、视觉、超电、传感器等）：
    //     Sys_Health_Register_Device(My_Device_Probe, &my_device);
    //     辅助设备在探针中设 sample->Optional = true，离线只告警不锁死控制许可。

    for (;;)
    {
        const Enum_Sys_Health_State state = SYS_Status.Update();

        // [2] 如需自定义状态判断、指示灯颜色或告警音效，在此读取 state / SYS_Health 并覆写。
        (void) state;

        period.Wait();
    }
}
