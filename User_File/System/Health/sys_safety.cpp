/**
 * @file    sys_safety.cpp
 * @author  zzm
 * @brief   统一健康许可、导出停机请求和 CAN 运动帧处置
 */

#include "sys_safety.h"
#include "bsp_can.h"
#include "sys_health.h"

static bool Export_Stop;

bool Sys_Safety_Is_Exporting(void)
{
    return __atomic_load_n(&Export_Stop, __ATOMIC_ACQUIRE);
}

bool Sys_Safety_Is_Safe(void)
{
    return !Sys_Safety_Is_Exporting() && Sys_Health_Is_Safe();
}

static void Apply_Motion(bool allow)
{
    BSP_CAN_SetMotionAllowed(allow);
    if (!allow)
    {
        BSP_CAN_DiscardPendingSlots();
    }
}

bool Sys_Safety_Update_Motion(void)
{
    const bool allow = Sys_Safety_Is_Safe();
    Apply_Motion(allow);
    return allow;
}

void Sys_Safety_Latch_Boot_Export(void)
{
    __atomic_store_n(&Export_Stop, true, __ATOMIC_RELEASE);
}

void Sys_Safety_Set_Export(bool enable)
{
    __atomic_store_n(&Export_Stop, enable, __ATOMIC_RELEASE);
    if (enable)
    {
        Apply_Motion(false);
    }
}
