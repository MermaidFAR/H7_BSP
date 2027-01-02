/**
 * @file    Transport_Task.cpp
 * @author  zzm
 * @brief   处理 CDC1 / RTT 命令行及 EricTool 遥测，存储请求交给 Storage_Task
 */

#include "sys_transport.h"
#include "user_task.h"

extern "C" void Transport_Task(void *argument)
{
    (void) argument;

    SYS_Transport.Init();

    // [1] 可在此替换 EricTool 遥测通道，或绑定上位机/视觉/裁判系统串口回调：
    //     EricTool_USB.Set_Data(my_channels, count);
    //     UART_Init(&huart1, My_Host_Rx_Callback);

    for (;;)
    {
        SYS_Transport.Service();

        // [2] 在此执行自定义上位机通信协议发送、解包或心跳维护。
        osDelay(1U);
    }
}
