/**
 * @file    sys_profile.cpp
 * @author  zzm
 * @brief   DWT 周期采样与定点滑动平均
 */

#include "sys_profile.h"
#include "sys_critical.h"
#include <string.h>
#if !defined(__ARM_ARCH_7EM__)
#include "sys_timestamp.h"
#endif

static Struct_Sys_Profile_Stat Profile_Stats[SYS_PROFILE_MAX_SLOTS];
static uint64_t Profile_Avg_Q3[SYS_PROFILE_MAX_SLOTS];
static uint32_t Profile_Cycles_Per_us = 1U;

void Sys_Profile_Init(void)
{
#if defined(__ARM_ARCH_7EM__)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->LSR & 3U) == 3U)
    {
        DWT->LAR = 0xC5ACCE55U;
    }
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t mhz = SystemCoreClock / 1000000U;
    Profile_Cycles_Per_us = mhz != 0U ? mhz : 1U;
#endif
}

#if !defined(__ARM_ARCH_7EM__)
uint32_t Sys_Profile_Begin(void)
{
    return (uint32_t) SYS_Timestamp_Get_Microsecond();
}
#endif

void Sys_Profile_End(Enum_Sys_Profile_Slot slot, uint32_t start_cycles, uint32_t budget_us)
{
    const uint32_t cycles = Sys_Profile_Begin() - start_cycles;
    if ((uint32_t) slot >= SYS_PROFILE_MAX_SLOTS)
    {
        return;
    }
    const uint32_t elapsed = cycles == 0U ? 0U : 1U + (cycles - 1U) / Profile_Cycles_Per_us;
    Struct_Sys_Profile_Stat *stat = &Profile_Stats[slot];
    const uint32_t primask = SYS_Enter_Critical();
    // 保留三位二进制小数，避免逐次舍入丢失小幅变化。
    uint64_t avg = Profile_Avg_Q3[slot];
    avg = stat->Sample_Count == 0U ? (uint64_t) elapsed << 3 : avg - ((avg + 4U) >> 3) + elapsed;
    Profile_Avg_Q3[slot] = avg;
    stat->Avg_us = (uint32_t) ((avg + 4U) >> 3);
    stat->Last_us = elapsed;
    stat->Budget_us = budget_us;
    if (elapsed > stat->Max_us)
    {
        stat->Max_us = elapsed;
    }
    if (budget_us != 0U && elapsed > budget_us && stat->Overrun_Count != UINT32_MAX)
    {
        stat->Overrun_Count++;
    }
    if (stat->Sample_Count != UINT32_MAX)
    {
        stat->Sample_Count++;
    }
    SYS_Exit_Critical(primask);
}

bool Sys_Profile_Get_Stat(Enum_Sys_Profile_Slot slot, Struct_Sys_Profile_Stat *out)
{
    if ((uint32_t) slot >= SYS_PROFILE_MAX_SLOTS || out == nullptr)
    {
        return false;
    }
    const uint32_t primask = SYS_Enter_Critical();
    *out = Profile_Stats[slot];
    SYS_Exit_Critical(primask);
    return true;
}

void Sys_Profile_Get_All(Struct_Sys_Profile_Stat out[SYS_PROFILE_MAX_SLOTS])
{
    if (out != nullptr)
    {
        const uint32_t primask = SYS_Enter_Critical();
        memcpy(out, Profile_Stats, sizeof(Profile_Stats));
        SYS_Exit_Critical(primask);
    }
}

void Sys_Profile_Reset(Enum_Sys_Profile_Slot slot)
{
    if ((uint32_t) slot < SYS_PROFILE_MAX_SLOTS)
    {
        const uint32_t primask = SYS_Enter_Critical();
        Profile_Stats[slot] = {};
        Profile_Avg_Q3[slot] = 0U;
        SYS_Exit_Critical(primask);
    }
}

void Sys_Profile_Reset_All(void)
{
    const uint32_t primask = SYS_Enter_Critical();
    memset(Profile_Stats, 0, sizeof(Profile_Stats));
    memset(Profile_Avg_Q3, 0, sizeof(Profile_Avg_Q3));
    SYS_Exit_Critical(primask);
}

const char *Sys_Profile_Slot_Name(Enum_Sys_Profile_Slot slot)
{
    static const char *const names[] = {
        "BMI088_VQF", "CONTROL_LOOP", "MPC", "POLICY_NN", "STORAGE_FLUSH", "USER_0", "USER_1", "USER_2"
    };
    static_assert(sizeof(names) / sizeof(names[0]) == SYS_PROFILE_MAX_SLOTS, "Missing profile slot name");
    return (uint32_t) slot < SYS_PROFILE_MAX_SLOTS ? names[slot] : "UNKNOWN";
}
