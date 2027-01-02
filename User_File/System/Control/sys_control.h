/**
 * @file    sys_control.h
 * @author  zzm
 * @brief   主控制任务的 1 kHz 周期接口
 */

#ifndef SYS_CONTROL_H
#define SYS_CONTROL_H

#include <stdint.h>

class Class_Sys_Control
{
  public:
    /** @brief 等待 TIM4 节拍，更新运动许可与辨识激励。只在 Control_Task 中调用。 */
    void Begin();
    bool Is_Safe() const { return Safe; }
    uint64_t Get_Now_us() const { return Now_us; }

    /** @brief 采样黑匣子并统计本拍耗时。正常与停机分支均须调用一次。 */
    void End();

  private:
    uint64_t Now_us = 0;
    uint32_t Start_Cycles = 0;
    bool Safe = false;
};

extern Class_Sys_Control SYS_Control;

#endif /* SYS_CONTROL_H */
