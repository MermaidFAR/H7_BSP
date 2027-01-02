/**
 * @file    Control_Task.cpp
 * @author  zzm
 * @brief   1 kHz 主控制任务
 */

#include "sys_blackbox.h"
#include "sys_control.h"
#include "user_task.h"

extern "C" void Control_Task(void *argument)
{
    (void) argument;

    // [1] 初始化电机、控制器和状态机。持续记录静态变量可用 SYS_Blackbox.Register(2, &yaw_rad)。

    for (;;)
    {
        SYS_Control.Begin();

        if (SYS_Control.Is_Safe())
        {
            // [2] 读取反馈、计算控制量并更新电机目标。用 SYS_Control.Get_Cycle_Start_us() 读取本轮起始时间。
        }
        else
        {
            // [3] 运动帧已被拦截。在此复位积分，并按电机协议发送失能或零力矩指令。
        }

        // [4] 按需记录通道 2～15，例如 SYS_Blackbox.Set_Value(3, motor_current)。
        SYS_Control.End();
    }
}
