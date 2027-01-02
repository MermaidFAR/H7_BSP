/**
 * @file    user_task.h
 * @author  zzm
 * @brief   CMSIS-RTOS2 任务入口，供 Core/Src/freertos.c 创建线程。
 * @note    C 链接名称须与 CubeMX 生成的弱入口一致。优先级和栈大小在 H7_BSP.ioc 中配置。
 */

#ifndef USER_TASK_H
#define USER_TASK_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "cmsis_os2.h"

    /** @brief SPI2 标志唤醒，续读 FIFO 并逐帧解算姿态。 */
    void BMI088_Task(void *argument);
    /** @brief 发送通知或 1 个节拍超时，处理总线恢复、队列和周期槽。 */
    void Can_Tx_Task(void *argument);
    /** @brief TIM4 每 1 ms 唤醒，执行控制逻辑与同步采样。 */
    void Control_Task(void *argument);
    /** @brief 上层融合扩展，默认等待线程标志 0x0001。 */
    void Ins_Task(void *argument);
    /** @brief 按健康巡检周期更新状态、事件及声光提示。 */
    void Status_Task(void *argument);
    /** @brief 仲裁片外 Flash，处理参数、日志、快照与只读导出。 */
    void Storage_Task(void *argument);
    /** @brief 按 1 ms 逻辑节拍分发板载与用户回调。 */
    void TIM1msTask(void *argument);
    /** @brief 启动 USB，处理调试命令和遥测发送。 */
    void Transport_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* USER_TASK_H */
