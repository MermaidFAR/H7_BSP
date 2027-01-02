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

    // [1] DJI、DM 的 Init() 和 QD4310_Init() 已负责注册电机探针。
    //     遥控器、视觉等额外数据源可在此注册，探针应快速返回。
    //     Sys_Health_Register_Device(My_Device_Probe, &my_device);
    //     辅助设备在探针中设 sample->Optional = true，离线只告警不锁死控制许可。

    for (;;)
    {
        // 发布健康快照并记录状态变化。健康许可从允许转为禁止时，向黑匣子请求故障快照。
        const Enum_Sys_Health_State state = SYS_Status.Update();

        // [2] 可按 state 自定义声光提示。快于巡检周期的瞬时故障由检测方主动记录。
        (void) state;

        period.Wait();
    }
}
