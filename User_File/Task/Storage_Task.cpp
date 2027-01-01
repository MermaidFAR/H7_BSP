/**
 * @file    Storage_Task.cpp
 * @author  zzm
 * @brief   低优先级存储任务
 */

#include "bsp_bmi088.h"
#include "bsp_w25q64jv.h"
#include "sys_param.h"
#include "sys_storage.h"
#ifdef H7_USB_USE_CHERRYUSB
#include "sys_virtual_fat.h"
extern "C" void USB_MSC_Poll(void);
#endif
#include "user_task.h"
#include <string.h>

// 只注册配置副本。BMI088 两个 setter 仅允许在 Init 之前调用。
static bool Register_Params(void)
{
    static Struct_BMI088_Calibration calibration;
    static float rotation[9];
    static uint32_t eric_div_ticks = 1U;
    calibration = BSP_BMI088.Get_Calibration();
    memcpy(rotation, BSP_BMI088.Get_Mount_Rotation().Data, sizeof(rotation));
    const Struct_Sys_Param_Desc params[] = {
        {"imu.calibration", SYS_PARAM_TYPE_BLOB, &calibration, sizeof(calibration), 0.0f, 0.0f, nullptr},
        {"imu.mount", SYS_PARAM_TYPE_BLOB, rotation, sizeof(rotation), 0.0f, 0.0f, nullptr},
        {"eric.div_ticks", SYS_PARAM_TYPE_UINT32, &eric_div_ticks, sizeof(eric_div_ticks), 1.0f, 1000.0f, nullptr}};
    return Sys_Param_Register(params, sizeof(params) / sizeof(params[0]));
}

extern "C" void Storage_Task(void *argument)
{
    (void) argument;
    while (!init_finished)
    {
        osDelay(5U);
    }
    if (!BSP_W25Q64JV.Is_Initialized() || !Register_Params() ||
        (!Sys_Storage_Init() && !Sys_Storage_Is_Ready()))
    {
        osThreadExit();
        return;
    }
    for (;;)
    {
#ifdef H7_USB_USE_CHERRYUSB
        Sys_Virtual_FAT_Service();
        USB_MSC_Poll();
        if (Sys_Virtual_FAT_Is_Ready())
        {
            osDelay(1U);
            continue;
        }
#endif
        if (!Sys_Storage_Service())
        {
            osDelay(5U);
        }
    }
}
