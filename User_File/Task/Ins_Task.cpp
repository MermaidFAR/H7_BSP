/**
 * @file    Ins_Task.cpp
 * @author  zzm
 * @brief   轮速里程计、视觉融合或导航状态估计的扩展入口。BMI088_Task 已完成底层姿态解算。
 * @note    默认栈 1 KiB、优先级 osPriorityLow。接入大矩阵前在 H7_BSP.ioc 核对栈空间。
 */

#include "sys_period.h"
#include "user_task.h"

extern "C" void Ins_Task(void *argument)
{
    (void) argument;

    // [1] 默认没有事件生产者，任务阻塞待机。接入数据源后向 InsTaskHandle 置位 0x0001。
    //     若改用 2 ms 周期，在此定义 Class_Sys_Period period; 并调用 period.Init(2U)。

    for (;;)
    {
        // [2] 周期模式用 period.Wait() 替换下方等待。事件模式需要逐帧处理时，另用队列保存样本。
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);

        // [3] 在此读取姿态和外部观测。融合结果以快照交给控制任务，避免控制环等待运算完成。
    }
}
