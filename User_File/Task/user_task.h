/**
 * @file    user_task.h
 * @author  zzm
 * @brief   FreeRTOS 用户任务入口声明
 */

#ifndef USER_TASK_H
#define USER_TASK_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "cmsis_os2.h"

    void BMI088_Task(void *argument);
    void Can_Tx_Task(void *argument);
    void Control_Task(void *argument);
    void Ins_Task(void *argument);
    void Status_Task(void *argument);
    void Storage_Task(void *argument);
    void TIM1msTask(void *argument);
    void Transport_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* USER_TASK_H */