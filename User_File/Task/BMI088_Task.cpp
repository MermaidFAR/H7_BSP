/**
 * @file    BMI088_Task.cpp
 * @author  zzm
 * @brief   SPI2 接收完成后续读陀螺仪 FIFO，并在任务中逐样本执行 VQF 解算。
 * @note    本任务优先级高于控制环。轮速、视觉等上层融合放在 Ins_Task。
 */

#include "bsp_bmi088.h"
#include "user_task.h"
#include "sys_profile.h"

extern "C" void BMI088_Task(void *)
{
    for (;;)
    {
        // 位 0 表示样本已入队，位 1 表示 FIFO 需要续传。两位可同时到达，先续传。
        const uint32_t flags =
            osThreadFlagsWait(0x0003, osFlagsWaitAny, osWaitForever);

        if ((flags & 0x0002) != 0U)
        {
            BSP_BMI088.BMI088_Service_Transfer(true);
        }

        // 同一标志可合并多次通知。以队列深度决定解算次数，500 µs 预算按单帧统计。
        if (BSP_BMI088.BMI088_Gyro.Get_Queue_Depth() != 0U)
        {
            do
            {
                const uint32_t start_cycles = Sys_Profile_Begin();
                BSP_BMI088.Calculate();
                Sys_Profile_End(SYS_PROFILE_SLOT_BMI088_VQF, start_cycles, 500U);
            } while (BSP_BMI088.BMI088_Gyro.Get_Queue_Depth() != 0U);

            // 每批结束尝试发布健康计数和欧拉角，驱动内部限制两次发布至少间隔 5 ms。
            BSP_BMI088.Publish_Health_And_Telemetry();
        }
    }
}
