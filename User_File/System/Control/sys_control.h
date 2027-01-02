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

    /** @brief 返回本拍综合运动许可（健康快照与导出联锁均允许时为 true）。 */
    bool Is_Safe() const { return Safe; }

    /** @brief 返回 Begin() 唤醒后记录的周期起始时间（μs），本轮内保持不变。 */
    uint64_t Get_Cycle_Start_us() const { return Cycle_Start_us; }

    /** @brief 采样黑匣子并统计本拍耗时。正常与停机分支均须调用一次。 */
    void End();

  private:
    uint64_t Cycle_Start_us = 0;
    uint32_t Start_Cycles = 0;
    bool Safe = false;
};

extern Class_Sys_Control SYS_Control;

#endif /* SYS_CONTROL_H */
