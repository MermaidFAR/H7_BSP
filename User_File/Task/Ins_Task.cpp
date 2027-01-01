/**
 * @file    Ins_Task.cpp
 * @author  zzm
 * @brief   上层惯导/融合算法扩展任务（底层 2 kHz 姿态解算已在 BMI088_Task 完成）
 */

#include "user_task.h"

/* Private function declarations ---------------------------------------------*/

static inline void Ins_Wait_Period_ms(uint32_t *next_tick, uint32_t period_ms);

/* Task entry ----------------------------------------------------------------*/

extern "C" void Ins_Task(void *argument)
{
    (void) argument;

    // [1] 定位：用于轮速里程计融合、EKF、SLAM 预积分或导航状态估计（不阻塞 1 kHz 控制环）。
    //     注意：当前 CubeMX 默认给 InsTask 分配 1 KB 栈与 osPriorityLow；
    //          加入矩阵或融合算法前，请在 H7_BSP.ioc 中调大栈并按需提高优先级。
    //     示例定时运行：uint32_t next_tick = osKernelGetTickCount();

    for (;;)
    {
        // [2] 默认事件待机：接入周期融合算法时，可替换为 Ins_Wait_Period_ms(&next_tick, 2U);
        //     并读取 BSP_BMI088.Get_Euler_Angle() / Get_Gyro_Body() / Get_Accel_Body()。
        osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);
    }
}

/* ==================== 框架内部辅助实现（一般无需修改） ==================== */

static inline void Ins_Wait_Period_ms(uint32_t *next_tick, uint32_t period_ms)
{
    const uint32_t step = period_ms > 0U ? period_ms : 1U;
    *next_tick += step;
    const uint32_t now = osKernelGetTickCount();
    if ((int32_t) (now - *next_tick) >= 0)
    {
        *next_tick = now + step;
    }
    osDelayUntil(*next_tick);
}
