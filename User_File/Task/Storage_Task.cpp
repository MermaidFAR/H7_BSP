/**
 * @file    Storage_Task.cpp
 * @author  zzm
 * @brief   后台处理参数、事件、A/B 波形、独立快照、崩溃归档与 U 盘导出
 */

#include "sys_param.h"
#include "sys_storage_service.h"
#include "user_task.h"

extern "C" void Storage_Task(void *argument)
{
    (void) argument;

    // 等待板级初始化，检查 W25Q64JV 并注册板载参数。准备失败时结束本任务。
    if (!Sys_Storage_Prepare_Board())
    {
        osThreadExit();
        return;
    }

    // [1] 挂载前注册掉电参数，检查注册结果。描述表会被复制，参数变量和显式默认值须长期有效。
    //     static float my_kp = 1.0f;
    //     static const Struct_Sys_Param_Desc user_params[] = {
    //         {"ctrl.kp", SYS_PARAM_TYPE_FLOAT, &my_kp, sizeof(my_kp), 0.0f, 100.0f, nullptr},
    //     };
    //     Sys_Param_Register(user_params, sizeof(user_params) / sizeof(user_params[0]));

    // 挂载时恢复参数、归档待处理崩溃并读取运行目录。录波开始条件由运行管理服务判断。
    if (!Sys_Storage_Mount())
    {
        osThreadExit();
        return;
    }

    for (;;)
    {
        // 有积压时连续处理。U 盘导出期间独占读锁，后台服务轮询 MSC 并每轮让出 1 个节拍。
        if (Sys_Storage_Run_Background())
        {
            continue;
        }

        // [2] 空闲时可处理短时标定请求，访问 Flash 仍须经过存储仲裁。
        osDelay(5U);
    }
}
