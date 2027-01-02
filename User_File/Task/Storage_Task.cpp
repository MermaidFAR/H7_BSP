/**
 * @file    Storage_Task.cpp
 * @author  zzm
 * @brief   后台处理参数、事件、BB02 波形、故障快照、崩溃归档与 U 盘导出
 */

#include "sys_param.h"
#include "sys_storage_service.h"
#include "user_task.h"

extern "C" void Storage_Task(void *argument)
{
    (void) argument;

    if (!Sys_Storage_Prepare_Board())
    {
        osThreadExit();
        return;
    }

    // [1] 在此注册应用掉电参数（须在下方 Sys_Storage_Mount() 挂载 KVDB 之前完成）：
    //     static float my_kp = 1.0f;
    //     static const Struct_Sys_Param_Desc user_params[] = {
    //         {"ctrl.kp", SYS_PARAM_TYPE_FLOAT, &my_kp, sizeof(my_kp), 0.0f, 100.0f, nullptr},
    //     };
    //     Sys_Param_Register(user_params, sizeof(user_params) / sizeof(user_params[0]));

    if (!Sys_Storage_Mount())
    {
        osThreadExit();
        return;
    }

    for (;;)
    {
        if (Sys_Storage_Run_Background())
        {
            continue;
        }

        // [2] 非导出空闲态：可在此执行自定义低频 Flash 存取或标定落盘请求。
        osDelay(5U);
    }
}
