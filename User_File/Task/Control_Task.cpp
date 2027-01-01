/**
 * @file    Control_Task.cpp
 * @author  zzm
 * @brief   一毫秒控制循环
 */

#include "bsp_can.h"
#include "sys_profile.h"
#include "sys_cli.h"
#include "sys_blackbox.h"
#include "sys_timestamp.h"
#include "sys_health.h"
#ifdef H7_USB_USE_CHERRYUSB
#include "sys_virtual_fat.h"
#endif
#include "user_task.h"

extern "C" void Control_Task(void *argument)
{
    (void) argument;
    // RTOS 以 osPriorityHigh1 创建本任务，调度优先级介于 BMI088 解算与 CAN 发送之间。

    // 在此初始化应用控制模块。

    for (;;)
    {
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);
        const uint32_t start_cycles = Sys_Profile_Begin();
#ifdef H7_USB_USE_CHERRYUSB
        const bool exporting = Sys_Virtual_FAT_Stop_Required();
#else
        constexpr bool exporting = false;
#endif
        const bool safe = !exporting && Sys_Health_Is_Safe();
        bool sysid_active;
        const float sysid_out = Sys_CLI_Step_SysID_1kHz(safe, &sysid_active);
        if (!safe)
        {
            BSP_CAN_SetMotionAllowed(false);
            BSP_CAN_DiscardPendingSlots();
            // 应用在此接入零力矩、失能和安全反馈查询。
        }
        else
        {
            BSP_CAN_SetMotionAllowed(true);
            // 在此计算并更新本周期的控制输出。
        }
        // 500 Hz。激励首拍对齐采样相位，避免漏掉仅持续一拍的激励。
        // 通道 0 为母线电压（V），通道 1 为激励参考值，不直接驱动执行器。
        static bool sample, was_active;
        sample = !sample || (sysid_active && !was_active);
        was_active = sysid_active;
        if (sample && !exporting)
        {
            Struct_Sys_Blackbox_Frame frame = {};
            frame.Timestamp_us = SYS_Timestamp_Get_Microsecond();
            frame.Flags = safe ? (uint16_t) SYS_BLACKBOX_SAFE : 0U;
            frame.Channel_Mask = 1U;
            frame.Values[0] = SYS_Health.Power_Voltage_V;
            if (sysid_active)
            {
                frame.Flags |= SYS_BLACKBOX_SYSID_ACTIVE;
                frame.Channel_Mask |= (1U << 1);
                frame.Values[1] = sysid_out;
            }
            Sys_Blackbox_Push(&frame);
        }
        Sys_Profile_End(SYS_PROFILE_SLOT_CONTROL_LOOP, start_cycles, 1000U);
    }
}
