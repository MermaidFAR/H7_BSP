/**
 * @file    Can_Tx_Task.cpp
 * @brief   FDCAN 发送服务，收到提交通知或等待超时后处理各总线。
 * @author  zzm
 * @note    应用通过设备驱动或 CAN_Tx_* 接口提交完整帧，提交成功只表示 BSP 已接收。
 * @version 1.0
 * @date    2026-05-16
 */

#include "user_task.h"

#include "bsp_can.h"

extern "C" void Can_Tx_Task(void *)
{
    for (;;)
    {
        // 先处理 Bus-Off 恢复。一次性帧按总线排队，周期帧每个总线与 ID 只取最新未发送版本。
        BSP_CAN_Recover();
        BSP_CAN_SendAsync();
        BSP_CAN_SendPer();
        // 最多等待 1 个内核节拍，硬件 FIFO 暂满时即使没有新提交也能继续重试。
        osThreadFlagsWait(BSP_CAN_TX_READY_FLAG, osFlagsWaitAny, 1U);
    }
}
