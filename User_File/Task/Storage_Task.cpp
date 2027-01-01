/**
 * @file    Storage_Task.cpp
 * @author  zzm
 * @brief   低优先级存储任务（上简下详：掉电参数与存储业务写在顶部）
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

/* Private function declarations ---------------------------------------------*/

static bool Storage_Wait_And_Register_Board(void);
static bool Storage_Mount_Ready(void);
static bool Storage_Service_Step(void);

/* Task entry ----------------------------------------------------------------*/

extern "C" void Storage_Task(void *argument)
{
    (void) argument;

    // 框架保底：等待板级初始化完成、检查片外 Flash 并注册板载默认参数。
    if (!Storage_Wait_And_Register_Board())
    {
        osThreadExit();
        return;
    }

    // [1] 在此注册应用掉电参数（须在下方 Storage_Mount_Ready() 挂载 KVDB 之前完成）：
    //     static float my_kp = 1.0f;
    //     static const Struct_Sys_Param_Desc user_params[] = {
    //         {"ctrl.kp", SYS_PARAM_TYPE_FLOAT, &my_kp, sizeof(my_kp), 0.0f, 100.0f, nullptr},
    //     };
    //     Sys_Param_Register(user_params, sizeof(user_params) / sizeof(user_params[0]));

    if (!Storage_Mount_Ready())
    {
        osThreadExit();
        return;
    }

    for (;;)
    {
        // 框架保底：处理 U 盘导出(VirtualFAT/MSC)、CLI 异步存参及黑匣子落盘。
        if (Storage_Service_Step())
        {
            continue;
        }

        // [2] 非导出空闲态：可在此执行自定义低频 Flash 存取或标定落盘请求。
        osDelay(5U);
    }
}

/* ==================== 框架内部辅助实现（一般无需修改） ==================== */

// 只注册配置副本。BMI088 两个 setter 仅允许在 Init 之前调用。
static bool Register_Board_Params(void)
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

static bool Storage_Wait_And_Register_Board(void)
{
    while (!init_finished)
    {
        osDelay(5U);
    }
    return BSP_W25Q64JV.Is_Initialized() && Register_Board_Params();
}

static bool Storage_Mount_Ready(void)
{
    return Sys_Storage_Init() || Sys_Storage_Is_Ready();
}

static bool Storage_Service_Step(void)
{
#ifdef H7_USB_USE_CHERRYUSB
    Sys_Virtual_FAT_Service();
    USB_MSC_Poll();
    if (Sys_Virtual_FAT_Is_Ready())
    {
        osDelay(1U);
        return true;
    }
#endif
    return Sys_Storage_Service();
}
