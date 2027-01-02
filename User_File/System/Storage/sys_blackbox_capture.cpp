/**
 * @file    sys_blackbox_capture.cpp
 * @author  zzm
 * @brief   1 kHz 同步采样与通道注册管理（单次运行内数据类型与分频固定）
 */

#include "sys_blackbox.h"
#include "bb02.h"
#include "storage_internal.h"
#include "sys_critical.h"
#include "sys_safety.h"
#include <math.h>
#include <string.h>

Class_Sys_Blackbox SYS_Blackbox;
static bool Frozen, Enabled, Locked;
static uint32_t Rate = 500, Tick;
static bool Was_Active;
static uint16_t Pending_Mask;

struct Channel
{
    const volatile void *Source;
    Struct_BB02_Channel Meta;
    uint16_t Divider, Wait;
    float Pending;
};
static Channel Channels[BB02_CHANNEL_COUNT];

bool Sys_Blackbox_Is_Enabled()
{
    return __atomic_load_n(&Enabled, __ATOMIC_ACQUIRE);
}
bool Sys_Blackbox_Is_Frozen()
{
    return __atomic_load_n(&Frozen, __ATOMIC_ACQUIRE);
}

static bool Recording()
{
    return Storage_Run_Active() && Sys_Blackbox_Is_Enabled() && !Sys_Blackbox_Is_Frozen() &&
           !Sys_Safety_Is_Exporting();
}

bool Sys_Blackbox_Set_Value(uint32_t ch, float value)
{
    if (ch < 2 || ch >= BB02_CHANNEL_COUNT)
        return false;
    const uint32_t key = SYS_Enter_Critical();
    Channel &c = Channels[ch];
    const bool ok = Recording() && !c.Source && c.Meta.Type == BB02_TYPE_FLOAT32;
    if (ok)
    {
        c.Pending = value;
        Pending_Mask |= 1U << ch;
    }
    SYS_Exit_Critical(key);
    return ok;
}

bool Class_Sys_Blackbox::Set_Sample_Rate(uint32_t hz)
{
    if (!hz || hz > 1000 || 1000 % hz)
        return false;
    const uint32_t key = SYS_Enter_Critical();
    bool ok = !Locked;
    for (unsigned i = 2; ok && i < BB02_CHANNEL_COUNT; ++i)
    {
        const Channel &c = Channels[i];
        if (c.Source && !(c.Meta.Flags & 2U) && hz % c.Meta.Rate_Hz)
            ok = false;
    }
    if (ok)
        Rate = hz;
    SYS_Exit_Critical(key);
    return ok;
}

bool Class_Sys_Blackbox::Bind(uint32_t ch, const volatile void *source, Enum_BB02_Type type, uint32_t hz,
                              const char *name, const char *unit, float scale)
{
    Struct_BB02_Channel meta = {};
    const uint32_t width = BB02_Width(type);
    if (ch < 2 || ch >= BB02_CHANNEL_COUNT || !source || !width || (uintptr_t) source % width || !name || !unit ||
        !isfinite(scale) || scale == 0 || hz > 1000 || strnlen(name, sizeof(meta.Name)) >= sizeof(meta.Name) ||
        strnlen(unit, sizeof(meta.Unit)) >= sizeof(meta.Unit))
        return false;
    strcpy(meta.Name, name);
    strcpy(meta.Unit, unit);
    meta.Type = type;
    meta.Scale = scale;
    meta.Flags = hz ? 1U : 3U;
    const uint32_t key = SYS_Enter_Critical();
    Channel &c = Channels[ch];
    meta.Rate_Hz = hz ? hz : Rate;
    // 目录锁定后，重新绑定须保持类型、实际频率、比例、名称和单位一致。
    const bool ok = !c.Source && !(Pending_Mask & (1U << ch)) && Rate % meta.Rate_Hz == 0 &&
                    (!Locked || (type == c.Meta.Type && meta.Rate_Hz == c.Meta.Rate_Hz && scale == c.Meta.Scale &&
                                 !memcmp(meta.Name, c.Meta.Name, sizeof meta.Name) &&
                                 !memcmp(meta.Unit, c.Meta.Unit, sizeof meta.Unit)));
    if (ok)
    {
        c.Source = source;
        if (!Locked)
            c.Meta = meta;
    }
    SYS_Exit_Critical(key);
    return ok;
}

bool Class_Sys_Blackbox::Unregister(uint32_t ch)
{
    if (ch < 2 || ch >= BB02_CHANNEL_COUNT)
        return false;
    const uint32_t key = SYS_Enter_Critical();
    const bool bound = Channels[ch].Source != nullptr;
    Channels[ch].Source = nullptr;
    if (!Locked)
        Channels[ch].Meta = {};
    SYS_Exit_Critical(key);
    return bound;
}

void Blackbox_End_Capture()
{
    const uint32_t key = SYS_Enter_Critical();
    Locked = false;
    Pending_Mask = 0;
    SYS_Exit_Critical(key);
}

void Blackbox_Begin_Capture(Struct_Run_Meta &meta)
{
    const uint32_t key = SYS_Enter_Critical();
    Locked = true;
    SYS_Exit_Critical(key);
    Tick = 0;
    Was_Active = false;
    meta.Rate = Rate;
    for (unsigned i = 0; i < BB02_CHANNEL_COUNT; ++i)
    {
        const uint32_t mask = SYS_Enter_Critical();
        Channel &c = Channels[i];
        if (!i)
            c.Meta = {(uint16_t) (Rate % 20 == 0 ? 20U : Rate), BB02_TYPE_FLOAT32, 1, 1, "voltage", "V"};
        else if (i == 1)
            c.Meta = {(uint16_t) Rate, BB02_TYPE_FLOAT32, 3, 1, "excitation", ""};
        else if (!c.Source)
            c.Meta = {(uint16_t) Rate, BB02_TYPE_FLOAT32, 2, 1, "", ""};
        if (c.Meta.Flags & 2U)
            c.Meta.Rate_Hz = Rate;
        c.Divider = Rate / c.Meta.Rate_Hz;
        c.Wait = 0;
        meta.Channel[i] = c.Meta;
        SYS_Exit_Critical(mask);
    }
}

static uint32_t Bits(float f)
{
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    return bits;
}

static uint32_t Read(const Channel &c)
{
    switch (c.Meta.Type)
    {
    case BB02_TYPE_BOOL:
        return *(const volatile bool *) c.Source;
    case BB02_TYPE_INT8:
        return (uint8_t) *(const volatile int8_t *) c.Source;
    case BB02_TYPE_UINT8:
        return *(const volatile uint8_t *) c.Source;
    case BB02_TYPE_INT16:
        return (uint16_t) *(const volatile int16_t *) c.Source;
    case BB02_TYPE_UINT16:
        return *(const volatile uint16_t *) c.Source;
    case BB02_TYPE_INT32:
        return (uint32_t) *(const volatile int32_t *) c.Source;
    case BB02_TYPE_UINT32:
        return *(const volatile uint32_t *) c.Source;
    default: // Bind 已检查类型，其余合法通道均为 BB02_TYPE_FLOAT32。
        return Bits(*(const volatile float *) c.Source);
    }
}

void Class_Sys_Blackbox::Sample_1kHz(uint64_t now_us, bool safe, float voltage, bool active, float excitation)
{
    if (!Recording())
    {
        Pending_Mask = 0;
        return;
    }
    // 首次激励与本拍强制对齐，之后回到全局整数分频。
    const bool force = active && !Was_Active;
    Was_Active = active;
    if (Tick && !force)
    {
        --Tick;
        return;
    }
    Tick = 1000U / Rate - 1U;
    Struct_BB02_Sample sample = {};
    sample.Timestamp_us = now_us;
    sample.Flags = (safe ? SYS_BLACKBOX_SAFE : 0) | (active ? SYS_BLACKBOX_SYSID_ACTIVE : 0);
    for (unsigned i = 0; i < BB02_CHANNEL_COUNT; ++i)
    {
        Channel &c = Channels[i];
        if (c.Wait)
        {
            --c.Wait;
            continue;
        }
        c.Wait = c.Divider - 1U;
        uint32_t value;
        if (i == 0)
            value = Bits(voltage);
        else if (i == 1)
        {
            if (!active)
                continue;
            value = Bits(excitation);
        }
        else
        {
            const uint32_t key = SYS_Enter_Critical();
            const bool valid = c.Source || (Pending_Mask & (1U << i));
            value = c.Source ? Read(c) : Bits(c.Pending);
            Pending_Mask &= ~(1U << i);
            SYS_Exit_Critical(key);
            if (!valid)
                continue;
        }
        // IEEE 754 指数全 1 对应 NaN / Inf，仅该通道的有效位保持为 0。
        if (c.Meta.Type == BB02_TYPE_FLOAT32 && (value & 0x7f800000U) == 0x7f800000U)
            continue;
        sample.Channel_Mask |= 1U << i;
        sample.Raw_Data[i] = value;
    }
    Blackbox_Push_Sample(sample);
}

void Sys_Blackbox_Set_Enabled(bool enabled)
{
    const uint32_t key = SYS_Enter_Critical();
    if (!enabled)
        Pending_Mask = 0;
    __atomic_store_n(&Enabled, enabled, __ATOMIC_RELEASE);
    SYS_Exit_Critical(key);
}

void Sys_Blackbox_Set_Frozen(bool frozen)
{
    const uint32_t key = SYS_Enter_Critical();
    if (frozen)
        Pending_Mask = 0;
    __atomic_store_n(&Frozen, frozen, __ATOMIC_RELEASE);
    SYS_Exit_Critical(key);
}
