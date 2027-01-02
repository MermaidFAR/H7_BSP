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

    // 默认在启动 USB 前绑定 CDC1 命令接收，启动后为 EricTool 配置偏航、俯仰和横滚通道。
    SYS_Transport.Init();

    // [1] 自定义遥测时包含 erictool.h，在此调用 EricTool_USB.Set_Data(my_channels, count)。
    //     通道指向的变量须长期有效。USART2 接收回调在 sys_init.cpp 的 UART_Init(&huart2, ...)
    //     处替换 nullptr，避免在任务中重新初始化正在收包的 DMA。回调只做短时收包。

    for (;;)
    {
        // 开启 CLI 时先处理 CDC1 / RTT 0 命令，再按 eric.div_ticks 对循环次数分频发送遥测。
        SYS_Transport.Service();

        // [2] 可分批解包、发送或维护心跳。每轮结束延时 1 个节拍，实际间隔还包含处理耗时。
        osDelay(1U);
    }
}
