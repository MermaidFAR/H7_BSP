/**
 * @file    Control_Task.cpp
 * @author  zzm
 * @brief   TIM4 每 1 ms 唤醒一次，执行应用闭环控制和同步采样。
 * @note    Begin 和 End 每拍各调用一次。耗时通信、文件读写放到相应后台任务。
 */

#include "sys_blackbox.h"
#include "sys_control.h"
#include "user_task.h"

extern "C" void Control_Task(void *argument)
{
    (void) argument;

    // [1] 在此初始化电机、控制器和状态机。电机及绑定变量的生命周期须覆盖整个使用期。
    //     录波开始前可调用 SYS_Blackbox.Register(2, &yaw_rad) 绑定静态变量，检查返回值。

    for (;;)
    {
        // 等待节拍，记下本轮起始时间，更新 CAN 运动许可和系统辨识激励。
        SYS_Control.Begin();

        if (SYS_Control.Is_Safe())
        {
            // [2] 读取反馈、计算目标并通过驱动提交指令。Get_Cycle_Start_us() 在本拍内保持不变。
        }
        else
        {
            // [3] 健康许可关闭、快照过期或正在导出。清理目标与积分，按驱动协议提交停机指令。
        }

        // [4] 临时 float 可用 SYS_Blackbox.Set_Value(3, motor_current) 发布到未绑定通道。
        //     CH2～15 留给应用。停机分支也要执行 End，保留故障后的有效样本和本拍耗时。
        SYS_Control.End();
    }
}
