/**
 * @file    sys_profile.h
 * @author  zzm
 * @brief   任务执行时间统计，包含抢占时间
 */

#ifndef SYS_PROFILE_H
#define SYS_PROFILE_H

#include <stdbool.h>
#include <stdint.h>
#if defined(__ARM_ARCH_7EM__)
#include "stm32h7xx.h"
#endif

#ifdef __cplusplus
extern "C"
{
#endif

typedef enum Enum_Sys_Profile_Slot
{
    SYS_PROFILE_SLOT_BMI088_VQF = 0,
    SYS_PROFILE_SLOT_CONTROL_LOOP,
    SYS_PROFILE_SLOT_MPC,
    SYS_PROFILE_SLOT_POLICY_NN,
    SYS_PROFILE_SLOT_STORAGE_FLUSH,
    SYS_PROFILE_SLOT_USER_0,
    SYS_PROFILE_SLOT_USER_1,
    SYS_PROFILE_SLOT_USER_2,
    SYS_PROFILE_MAX_SLOTS
} Enum_Sys_Profile_Slot;

typedef struct Struct_Sys_Profile_Stat
{
    uint32_t Last_us;
    uint32_t Avg_us; ///< 指数移动平均，最新样本权重为 1/8。
    uint32_t Max_us; ///< 该槽自初始化或上次清零以来的最大实测耗时，包含抢占。
    uint32_t Budget_us;
    uint32_t Overrun_Count;
    uint32_t Sample_Count;
} Struct_Sys_Profile_Stat;

/** @brief 启用周期计数器，保留已有计数与统计值。 */
void Sys_Profile_Init(void);
#if defined(__ARM_ARCH_7EM__)
static inline __attribute__((always_inline)) uint32_t Sys_Profile_Begin(void)
{
    return DWT->CYCCNT;
}
#else
uint32_t Sys_Profile_Begin(void);
#endif

/** @brief 单次测量须短于计数器回绕周期。微秒向上取整，预算为零时不计超时。 */
void Sys_Profile_End(Enum_Sys_Profile_Slot slot, uint32_t start_cycles, uint32_t budget_us);
bool Sys_Profile_Get_Stat(Enum_Sys_Profile_Slot slot, Struct_Sys_Profile_Stat *out);
void Sys_Profile_Get_All(Struct_Sys_Profile_Stat out[SYS_PROFILE_MAX_SLOTS]);
void Sys_Profile_Reset(Enum_Sys_Profile_Slot slot);
void Sys_Profile_Reset_All(void);
const char *Sys_Profile_Slot_Name(Enum_Sys_Profile_Slot slot);

#ifdef __cplusplus
}
#endif
#endif
