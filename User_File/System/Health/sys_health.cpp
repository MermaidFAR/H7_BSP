/**
 * @file    sys_health.cpp
 * @author  zzm
 * @brief   低频设备健康采集与状态发布
 */

#include "sys_health.h"
#include "bsp_bmi088.h"
#include "bsp_power.h"
#include "bsp_w25q64jv.h"
#include "sys_critical.h"
#include "sys_init.h"
#include "sys_fault.h"
#include "sys_timestamp.h"
#include <stddef.h>
#include <string.h>

extern "C"
{
    volatile Struct_Sys_Health SYS_Health __attribute__((used)) = {};
    volatile uint8_t SYS_Health_Buzzer_Mute __attribute__((used)) = 0;
}

struct Health_Tracking
{
    uint64_t First_Seen_us;
    uint64_t Last_Recovery_Timestamp_us;
    Struct_Sys_Health_Item Item;
    uint8_t Recovery_Count;
};

struct Health_Device_Tracking
{
    Health_Tracking Link;
    const char *Name;
    const void *Bus;
    uint32_t Id;
    Enum_Sys_Health_Device_Type Type;
    bool Feedback_Received;
};

struct Health_Device_Probe_Entry
{
    Sys_Health_Device_Probe_t Probe;
    void *Context;
};

static Struct_Sys_Health Health_Next;
static Health_Tracking Health_IMU;
static Health_Tracking Health_Power;
static Health_Device_Tracking Health_Devices[SYS_HEALTH_MAX_DEVICES];
static Health_Device_Probe_Entry Health_Device_Probes[SYS_HEALTH_MAX_DEVICES];
static uint32_t Previous_IMU_Counters[9];
static bool Previous_IMU_Valid;

static uint32_t Health_Age_ms(uint64_t now, uint64_t timestamp)
{
    uint64_t age = now >= timestamp ? (now - timestamp) / 1000 : 0;
    return age > UINT32_MAX ? UINT32_MAX : (uint32_t) age;
}

static void Health_Publish()
{
    Sys_Profile_Get_All(Health_Next.Profile);
    Health_Next.Crash_Record_Pending = Sys_Fault_Has_Pending_Record();
    Health_Next.Crash_Boot_Count = Sys_Fault_Get_Boot_Crash_Count();
    Health_Next.Updated_At_us = SYS_Timestamp.Get_Now_Microsecond();
    uint32_t interrupt_state = SYS_Enter_Critical();
    // 调试器可异步读取内存。复制期间首尾序号为奇数，完成后发布相同的偶数。
    uint32_t sequence = (SYS_Health.Sequence + 1) | 1;
    SYS_Health.Sequence = sequence;
    SYS_Health.Sequence_End = sequence;
    __DMB();
    const size_t begin = offsetof(Struct_Sys_Health, ABI_Version);
    const size_t end = offsetof(Struct_Sys_Health, Sequence_End);
    memcpy((uint8_t *) (void *) &SYS_Health + begin, (const uint8_t *) &Health_Next + begin, end - begin);
    __DMB();
    SYS_Health.Sequence_End = sequence + 1;
    __DMB();
    SYS_Health.Sequence = sequence + 1;
    SYS_Exit_Critical(interrupt_state);
}

static void Health_Set_State(Health_Tracking *tracking, Enum_Sys_Health_State state,
                             uint32_t reason, uint64_t sample_timestamp_us)
{
    if (state == HEALTH_OK && tracking->Item.State >= HEALTH_WARN)
    {
        // 仅在相邻巡检之间收到更新鲜的有效样本时推进恢复计数，
        // 避免单个孤立帧在较长超时窗口内连续满足多次恢复检查。
        if (tracking->Recovery_Count > 0U &&
            sample_timestamp_us != 0U &&
            sample_timestamp_us <= tracking->Last_Recovery_Timestamp_us)
        {
            tracking->Item.Reason |= HEALTH_REASON_RECOVERING;
            return;
        }
        tracking->Last_Recovery_Timestamp_us = sample_timestamp_us;

        // 连续通过恢复检查后才回到 HEALTH_OK，期间保留原状态和故障原因。
        if (++tracking->Recovery_Count < SYS_HEALTH_RECOVERY_CHECKS)
        {
            tracking->Item.Reason |= HEALTH_REASON_RECOVERING;
            return;
        }
    }
    tracking->Recovery_Count = 0U;
    tracking->Last_Recovery_Timestamp_us = 0U;
    tracking->Item.State = state;
    tracking->Item.Reason = reason;
}

static Enum_Sys_Health_State Health_Data_State(Health_Tracking *tracking, bool received,
                                               uint64_t timestamp_us, uint64_t timeout_us,
                                               uint64_t now_us, uint32_t *reason)
{
    if (tracking->Item.State == HEALTH_DISABLED)
    {
        tracking->First_Seen_us = now_us;
    }
    if (!received)
    {
        *reason |= HEALTH_REASON_NO_DATA;
        return now_us - tracking->First_Seen_us >= SYS_HEALTH_STARTUP_TIMEOUT_MS * 1000ULL
                   ? HEALTH_OFFLINE
                   : HEALTH_STARTING;
    }
    if (timestamp_us > now_us)
    {
        *reason |= HEALTH_REASON_TIMESTAMP;
        return HEALTH_FAULT;
    }
    if (now_us - timestamp_us > timeout_us)
    {
        *reason |= HEALTH_REASON_STALE;
        return HEALTH_OFFLINE;
    }
    return *reason != 0U ? HEALTH_WARN : HEALTH_OK;
}

static Enum_Sys_Health_State Health_Worse_State(Enum_Sys_Health_State first,
                                                Enum_Sys_Health_State second)
{
    // 先按运行影响归并故障、离线、未初始化和启动中，再比较其余状态。
    if (first == HEALTH_FAULT || second == HEALTH_FAULT)
    {
        return HEALTH_FAULT;
    }
    if (first == HEALTH_OFFLINE || second == HEALTH_OFFLINE)
    {
        return HEALTH_OFFLINE;
    }
    if (first == HEALTH_UNINIT || second == HEALTH_UNINIT)
    {
        return HEALTH_UNINIT;
    }
    if (first == HEALTH_STARTING || second == HEALTH_STARTING)
    {
        return HEALTH_STARTING;
    }
    return first > second ? first : second;
}

static Struct_Sys_Health_Item Health_Init_Item(uint32_t error_bit, bool initialized,
                                               Enum_Sys_Health_State ready_state)
{
    if ((Health_Next.Init_Errors & error_bit) != 0U)
    {
        return {HEALTH_FAULT, HEALTH_REASON_INIT_FAILED, UINT32_MAX};
    }
    return {initialized ? ready_state : HEALTH_UNINIT, HEALTH_REASON_NONE, UINT32_MAX};
}

static void Health_Update_Board_Init(void)
{
    Health_Next.Init_Errors = System_Get_Init_Errors();
    Health_Next.IMU = Health_Init_Item(SYSTEM_INIT_ERROR_BMI088, BSP_BMI088.Is_Initialized(), HEALTH_STARTING);
    Health_Next.Power = Health_Init_Item(SYSTEM_INIT_ERROR_ADC1, BSP_Power.Is_Initialized(), HEALTH_STARTING);
    Health_Next.Flash = Health_Init_Item(SYSTEM_INIT_ERROR_FLASH, BSP_W25Q64JV.Is_Initialized(), HEALTH_OK);
}

static Enum_Sys_Health_State Health_Board_State(void)
{
    if (Health_Next.Init_Errors != 0U)
    {
        return HEALTH_FAULT;
    }
    return Health_Worse_State(Health_Worse_State(Health_Next.IMU.State, Health_Next.Power.State),
                              Health_Next.Flash.State);
}

static uint32_t Health_IMU_Reasons(const Struct_BMI088_Health_Snapshot *imu)
{
    const uint32_t counters[] = {
        imu->SPI2_Error_Counter,
        imu->SPI_Transfer_Timeout_Counter,
        imu->SPI_Recovery_Counter,
        imu->Gyro_Queue_Drop_Count,
        imu->Gyro_FIFO_Overrun_Count,
        imu->Gyro_Outlier_Counter,
        imu->Accel_Update_Rejected_Counter,
        imu->Timestamp_Anomaly_Counter,
        imu->VQF_Reset_Counter,
    };
    const uint32_t reasons[] = {
        HEALTH_REASON_SPI,
        HEALTH_REASON_SPI,
        HEALTH_REASON_RECOVERY,
        HEALTH_REASON_SAMPLE_LOSS,
        HEALTH_REASON_SAMPLE_LOSS,
        HEALTH_REASON_INVALID_SAMPLE,
        HEALTH_REASON_INVALID_SAMPLE,
        HEALTH_REASON_TIMESTAMP,
        HEALTH_REASON_FILTER_RESET,
    };
    uint32_t reason = 0;
    // 累计计数只在相邻两次采集之间发生变化时触发新告警。
    for (uint32_t i = 0; i < sizeof(counters) / sizeof(counters[0]); ++i)
    {
        if (Previous_IMU_Valid && counters[i] != Previous_IMU_Counters[i])
            reason |= reasons[i];
        Previous_IMU_Counters[i] = counters[i];
    }
    Previous_IMU_Valid = true;
    return reason;
}

static void Health_Update_IMU(void)
{
    if (Health_Next.IMU.State != HEALTH_STARTING)
    {
        Health_IMU = {};
        Previous_IMU_Valid = false;
        return;
    }

    Struct_BMI088_Health_Snapshot imu;
    uint64_t sample_us;
    const bool received = BSP_BMI088.Get_Health_Snapshot(imu, sample_us);
    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    // 取较早的时间计算龄期，同时覆盖采样链和诊断发布停滞。
    const uint64_t timestamp_us = sample_us < imu.Published_At_Us ? sample_us : imu.Published_At_Us;
    Health_IMU.Item.Data_Age_ms = received ? Health_Age_ms(now_us, timestamp_us) : UINT32_MAX;
    uint32_t reason = received ? Health_IMU_Reasons(&imu) : 0U;
    Enum_Sys_Health_State state = Health_Data_State(&Health_IMU, received, timestamp_us,
                                                    SYS_HEALTH_IMU_TIMEOUT_MS * 1000ULL, now_us, &reason);
    if (received && (sample_us > now_us || imu.Published_At_Us > now_us))
    {
        state = HEALTH_FAULT;
        reason |= HEALTH_REASON_TIMESTAMP;
    }
    Health_Set_State(&Health_IMU, state, reason, received ? timestamp_us : 0U);
    Health_Next.IMU = Health_IMU.Item;
}

static void Health_Update_Power(void)
{
    if (Health_Next.Power.State != HEALTH_STARTING)
    {
        Health_Power = {};
        Health_Next.Power_Voltage_V = 0.0f;
        return;
    }

    uint64_t sample_us;
    const bool valid = BSP_Power.Get_Power_Voltage(&Health_Next.Power_Voltage_V, &sample_us);
    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    Health_Power.Item.Data_Age_ms = valid ? Health_Age_ms(now_us, sample_us) : UINT32_MAX;

    uint32_t reason = HEALTH_REASON_NONE;
    Enum_Sys_Health_State state = HEALTH_OK;
    if (valid)
    {
        if (Health_Next.Power_Voltage_V < SYS_HEALTH_MIN_POWER_V)
        {
            reason |= HEALTH_REASON_UNDERVOLTAGE;
            state = HEALTH_FAULT;
        }
    }
    else
    {
        // 上电时给 ADC 首帧留出等待窗口，进入运行态后丢失采样直接报故障。
        reason = HEALTH_REASON_ADC;
        state = Health_Data_State(&Health_Power, false, 0U, 0U, now_us, &reason);
        if (Health_Power.Item.State >= HEALTH_OK || state == HEALTH_OFFLINE)
        {
            state = HEALTH_FAULT;
        }
    }
    Health_Set_State(&Health_Power, state, reason, valid ? sample_us : 0U);
    Health_Next.Power = Health_Power.Item;
}

static void Health_Add_Device(uint8_t slot, const Struct_Sys_Health_Device_Sample *sample)
{
    // 用固定注册槽保存历史，发布时压紧有效设备，避免新增设备导致已有历史错位。
    Health_Device_Tracking *tracking = &Health_Devices[slot];
    if (tracking->Name != sample->Name || tracking->Bus != sample->Bus ||
        tracking->Id != sample->Id || tracking->Type != sample->Type ||
        (tracking->Feedback_Received && !sample->Feedback_Received))
    {
        tracking->Link = {};
        tracking->Name = sample->Name;
        tracking->Bus = sample->Bus;
        tracking->Id = sample->Id;
        tracking->Type = sample->Type;
    }
    tracking->Feedback_Received = sample->Feedback_Received;
    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    tracking->Link.Item.Data_Age_ms = sample->Feedback_Received
                                          ? Health_Age_ms(now_us, sample->Last_Feedback_us)
                                          : UINT32_MAX;
    uint32_t reason = HEALTH_REASON_NONE;
    Enum_Sys_Health_State state = Health_Data_State(&tracking->Link, sample->Feedback_Received,
                                                    sample->Last_Feedback_us,
                                                    sample->Feedback_Timeout_us, now_us, &reason);
    if (state == HEALTH_OK && sample->Device_Fault)
    {
        reason |= HEALTH_REASON_DEVICE_FAULT;
        state = HEALTH_FAULT;
    }
    Health_Set_State(&tracking->Link, state, reason,
                     sample->Feedback_Received ? sample->Last_Feedback_us : 0U);

    Struct_Sys_Health_Device *out = &Health_Next.Device[Health_Next.Device_Count++];
    out->Health = tracking->Link.Item;
    out->Name = sample->Name;
    out->Bus = sample->Bus;
    out->Id = sample->Id;
    out->Type = sample->Type;
    out->Enabled = sample->Enabled;
    out->Optional = sample->Optional;

    // 在线/离线计数与滞回后的发布状态保持一致；仅设备自报故障但链路正常时仍计入在线。
    const Enum_Sys_Health_State published_state = out->Health.State;
    const uint32_t link_loss_mask = HEALTH_REASON_NO_DATA | HEALTH_REASON_STALE | HEALTH_REASON_TIMESTAMP;
    const bool device_fault_while_online =
        published_state == HEALTH_FAULT &&
        (out->Health.Reason & HEALTH_REASON_DEVICE_FAULT) != 0U &&
        (out->Health.Reason & link_loss_mask) == 0U;
    if (published_state == HEALTH_OK || published_state == HEALTH_WARN || device_fault_while_online)
    {
        Health_Next.Online_Device_Count++;
    }
    else if (published_state >= HEALTH_OFFLINE)
    {
        Health_Next.Offline_Device_Count++;
    }

    if (sample->Optional)
    {
        if (published_state == HEALTH_WARN || published_state == HEALTH_OFFLINE ||
            published_state == HEALTH_FAULT || published_state == HEALTH_UNINIT)
        {
            Health_Next.Overall_State = Health_Worse_State(Health_Next.Overall_State, HEALTH_WARN);
        }
    }
    else
    {
        Health_Next.Overall_State = Health_Worse_State(Health_Next.Overall_State, published_state);
    }
}

static void Health_Update_Devices(void)
{
    const uint32_t previous_count = Health_Next.Device_Count;
    Health_Next.Device_Count = 0;
    Health_Next.Online_Device_Count = 0;
    Health_Next.Offline_Device_Count = 0;

    for (uint32_t i = 0; i < SYS_HEALTH_MAX_DEVICES; i++)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Sys_Health_Device_Probe_t probe = Health_Device_Probes[i].Probe;
        void *const context = Health_Device_Probes[i].Context;
        SYS_Exit_Critical(primask);

        if (probe == nullptr)
        {
            Health_Devices[i] = {};
            continue;
        }

        Struct_Sys_Health_Device_Sample sample = {};
        if (probe(context, &sample))
        {
            Health_Add_Device((uint8_t) i, &sample);
        }
        else
        {
            Health_Devices[i] = {};
        }
    }

    for (uint32_t i = Health_Next.Device_Count; i < previous_count; i++)
    {
        Health_Next.Device[i] = {};
    }
}

bool Sys_Health_Register_Device(Sys_Health_Device_Probe_t probe, void *context)
{
    if (probe == nullptr)
    {
        return false;
    }

    const uint32_t primask = SYS_Enter_Critical();
    int free_index = -1;
    for (uint32_t i = 0; i < SYS_HEALTH_MAX_DEVICES; i++)
    {
        if (Health_Device_Probes[i].Probe == probe && Health_Device_Probes[i].Context == context)
        {
            SYS_Exit_Critical(primask);
            return false;
        }
        if (Health_Device_Probes[i].Probe == nullptr && free_index < 0)
        {
            free_index = (int) i;
        }
    }
    if (free_index < 0)
    {
        SYS_Exit_Critical(primask);
        return false;
    }

    Health_Device_Probes[free_index].Context = context;
    __DMB();
    Health_Device_Probes[free_index].Probe = probe;
    SYS_Exit_Critical(primask);
    return true;
}

bool Sys_Health_Unregister_Device(Sys_Health_Device_Probe_t probe, void *context)
{
    if (probe == nullptr)
    {
        return false;
    }

    const uint32_t primask = SYS_Enter_Critical();
    for (uint32_t i = 0; i < SYS_HEALTH_MAX_DEVICES; i++)
    {
        if (Health_Device_Probes[i].Probe == probe && Health_Device_Probes[i].Context == context)
        {
            Health_Device_Probes[i].Probe = nullptr;
            Health_Device_Probes[i].Context = nullptr;
            SYS_Exit_Critical(primask);
            return true;
        }
    }
    SYS_Exit_Critical(primask);
    return false;
}

void Sys_Health_Init(void)
{
    Health_Next = {};
    Health_Next.ABI_Version = SYS_HEALTH_ABI_VERSION;
    Health_Next.ABI_Size = sizeof(Struct_Sys_Health);
    Health_IMU = {};
    Health_Power = {};
    memset(Health_Devices, 0, sizeof(Health_Devices));
    Previous_IMU_Valid = false;
    Health_Update_Board_Init();
    Health_Next.Overall_State = Health_Board_State();
    Health_Publish();
}

void Sys_Health_Update(void)
{
    Health_Next.Update_Count++;
    Health_Update_Board_Init();
    Health_Update_IMU();
    Health_Update_Power();
    Health_Next.Overall_State = Health_Board_State();
    Health_Update_Devices();
    // 电源必须正常。其他设备处于可恢复告警时仍允许控制任务运行。
    Health_Next.Safe_To_Run = Health_Next.Power.State == HEALTH_OK &&
                              (Health_Next.Overall_State == HEALTH_OK ||
                               Health_Next.Overall_State == HEALTH_WARN);
    Health_Publish();
}

bool Sys_Health_GetSnapshot(Struct_Sys_Health *snapshot)
{
    if (snapshot == nullptr)
    {
        return false;
    }
    const uint32_t primask = SYS_Enter_Critical();
    memcpy(snapshot, (const void *) &SYS_Health, sizeof(*snapshot));
    SYS_Exit_Critical(primask);
    return snapshot->ABI_Version == SYS_HEALTH_ABI_VERSION && snapshot->ABI_Size == sizeof(*snapshot) &&
           snapshot->Sequence == snapshot->Sequence_End && (snapshot->Sequence & 1U) == 0U;
}

bool Sys_Health_Is_Safe(void)
{
    const uint32_t primask = SYS_Enter_Critical();
    bool safe = SYS_Health.Safe_To_Run != 0U;
    if (safe)
    {
        const uint64_t updated_at_us = SYS_Health.Updated_At_us;
        const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
        safe = now_us >= updated_at_us && now_us - updated_at_us <= SYS_HEALTH_STALE_TIMEOUT_US;
    }
    SYS_Exit_Critical(primask);
    return safe;
}

Enum_Sys_Health_State Sys_Health_Get_Overall_State(void)
{
    return SYS_Health.Overall_State;
}

void Sys_Health_Set_Buzzer_Mute(bool mute)
{
    SYS_Health_Buzzer_Mute = mute;
}
