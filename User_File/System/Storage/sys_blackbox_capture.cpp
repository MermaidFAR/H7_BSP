/**
 * @file    sys_blackbox_capture.cpp
 * @author  zzm
 * @brief   用户通道发布、绑定及控制周期同步采样
 */

#include "sys_blackbox.h"
#include "sys_critical.h"
#include "sys_safety.h"
#include <math.h>

static bool Frozen, Enabled;
Class_Sys_Blackbox SYS_Blackbox;
static constexpr uint32_t First_User = 2U;
static constexpr uint32_t Channel_Count = SYS_BLACKBOX_CHANNEL_COUNT;
static const volatile float *Sources[Channel_Count - First_User];
static float Pending[Channel_Count - First_User];
static uint16_t Pending_Mask;

bool Sys_Blackbox_Is_Enabled(void)
{
    return __atomic_load_n(&Enabled, __ATOMIC_ACQUIRE);
}

static bool Recording()
{
    return Sys_Blackbox_Is_Enabled() && !Sys_Blackbox_Is_Frozen() && !Sys_Safety_Is_Exporting();
}

bool Sys_Blackbox_Set_Value(uint32_t channel, float value)
{
    if (channel < First_User || channel >= Channel_Count)
    {
        return false;
    }
    const uint32_t index = channel - First_User;
    const uint32_t mask = SYS_Enter_Critical();
    const bool accepted = Sources[index] == nullptr && Recording();
    if (accepted)
    {
        Pending[index] = value;
        Pending_Mask |= (uint16_t) (1U << channel);
    }
    SYS_Exit_Critical(mask);
    return accepted;
}

bool Class_Sys_Blackbox::Register(uint32_t channel, const volatile float *source)
{
    if (channel < First_User || channel >= Channel_Count || source == nullptr)
    {
        return false;
    }
    const uint32_t index = channel - First_User;
    const uint32_t mask = SYS_Enter_Critical();
    const bool available = Sources[index] == nullptr && (Pending_Mask & (1U << channel)) == 0U;
    if (available)
    {
        Sources[index] = source;
    }
    SYS_Exit_Critical(mask);
    return available;
}

bool Class_Sys_Blackbox::Unregister(uint32_t channel)
{
    if (channel < First_User || channel >= Channel_Count)
    {
        return false;
    }
    const uint32_t index = channel - First_User;
    const uint32_t mask = SYS_Enter_Critical();
    const bool bound = Sources[index] != nullptr;
    Sources[index] = nullptr;
    SYS_Exit_Critical(mask);
    return bound;
}

void Class_Sys_Blackbox::Sample_1kHz(uint64_t now_us, bool safe, float voltage_v,
                                     bool sysid_active, float sysid_out)
{
    // 常规隔拍采样。激励首拍强制采样并重排相位。
    static bool sample, was_active;
    sample = !sample || (sysid_active && !was_active);
    was_active = sysid_active;
    if (!Recording())
    {
        const uint32_t mask = SYS_Enter_Critical();
        Pending_Mask = 0U;
        SYS_Exit_Critical(mask);
        return;
    }
    if (!sample)
    {
        return;
    }

    Struct_Sys_Blackbox_Frame frame = {};
    frame.Timestamp_us = now_us;
    frame.Flags = safe ? (uint16_t) SYS_BLACKBOX_SAFE : 0U;
    frame.Channel_Mask = 1U;
    frame.Values[0] = voltage_v;
    if (sysid_active)
    {
        frame.Flags |= SYS_BLACKBOX_SYSID_ACTIVE;
        frame.Channel_Mask |= 1U << 1;
        frame.Values[1] = sysid_out;
    }

    // 在同一短临界区内读完绑定源并取走本批临时值，提交环形队列时已恢复中断。
    const uint32_t mask = SYS_Enter_Critical();
    for (uint32_t ch = First_User; ch < Channel_Count; ++ch)
    {
        const uint32_t index = ch - First_User;
        const volatile float *source = Sources[index];
        if (source != nullptr || (Pending_Mask & (1U << ch)) != 0U)
        {
            frame.Values[ch] = source != nullptr ? *source : Pending[index];
            frame.Channel_Mask |= (uint16_t) (1U << ch);
        }
    }
    Pending_Mask = 0U;
    SYS_Exit_Critical(mask);

    // 解析器跳过含非有限值的整帧。只标记异常通道无效，保留同拍其他诊断数据。
    for (uint32_t ch = 0; ch < Channel_Count; ++ch)
    {
        if (!isfinite(frame.Values[ch]))
        {
            frame.Values[ch] = 0.0f;
            frame.Channel_Mask &= (uint16_t) ~(1U << ch);
        }
    }
    Sys_Blackbox_Push(&frame);
}

void Sys_Blackbox_Set_Enabled(bool enabled)
{
    const uint32_t mask = SYS_Enter_Critical();
    if (!enabled)
    {
        Pending_Mask = 0U;
    }
    __atomic_store_n(&Enabled, enabled, __ATOMIC_RELEASE);
    SYS_Exit_Critical(mask);
}

void Sys_Blackbox_Set_Frozen(bool frozen)
{
    const uint32_t mask = SYS_Enter_Critical();
    if (frozen)
    {
        Pending_Mask = 0U;
    }
    __atomic_store_n(&Frozen, frozen, __ATOMIC_RELEASE);
    SYS_Exit_Critical(mask);
}

bool Sys_Blackbox_Is_Frozen(void)
{
    return __atomic_load_n(&Frozen, __ATOMIC_ACQUIRE);
}
