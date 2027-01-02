/**
 * @file    sys_recording.cpp
 * @author  zzm
 * @brief   有效运行边界、主电源稳态判定与 A/B 双份运行目录
 */

#include "bb02.h"
#include "sys_blackbox.h"
#include "sys_critical.h"
#include "storage_internal.h"
#include "sys_fault.h"
#include "sys_timestamp.h"
#include "sys_health.h"
#include "sys_safety.h"
#include "sys_storage.h"
#include <string.h>

static constexpr uint32_t RunMagic = 0x324e5552U; // RUN2
static const struct fal_partition *Meta;
static STORAGE_D1 Struct_Run_Meta Current_Run, Candidate, Verify;
static bool Active, Manual, Requested, Starting, Error, Booted;
static uint32_t Previous;
static uint64_t Good_Since, Last_Good;
static constexpr uint64_t Stable_us = 250000U;

bool Storage_Run_Active()
{
    return __atomic_load_n(&Active, __ATOMIC_ACQUIRE);
}
uint32_t Storage_Run_Id()
{
    return Current_Run.Run_Id;
}
uint32_t Storage_Run_Bank()
{
    return Current_Run.Bank;
}
const Struct_Run_Meta &Recording_Meta()
{
    return Current_Run;
}
void Recording_Fail()
{
    __atomic_store_n(&Error, true, __ATOMIC_RELEASE);
}
void Recording_Reset_Error()
{
    __atomic_store_n(&Error, false, __ATOMIC_RELEASE);
}

Struct_Recording_Status Sys_Recording_Status()
{
    const uint32_t key = SYS_Enter_Critical();
    Struct_Recording_Status status = {
        Current_Run.Run_Id, Current_Run.Bank,  Previous, Storage_Run_Active(), Manual, Error,
        Snapshot_Is_Busy(), Snapshot_Dropped()};
    SYS_Exit_Critical(key);
    return status;
}

bool Sys_Blackbox_Set_Mode(Enum_Blackbox_Mode mode)
{
    if (mode != BLACKBOX_AUTO && mode != BLACKBOX_MANUAL)
        return false;
    const uint32_t key = SYS_Enter_Critical();
    const bool ok = !Storage_Run_Active() && !Starting && !Requested;
    if (ok)
        Manual = mode == BLACKBOX_MANUAL;
    SYS_Exit_Critical(key);
    return ok;
}

bool Sys_Blackbox_Start_Run()
{
    const uint32_t key = SYS_Enter_Critical();
    const bool ok = !Error && !Sys_Safety_Is_Exporting() &&
                    (!Sys_Storage_Is_Ready() || (Sys_Blackbox_Is_Enabled() && !Sys_Blackbox_Is_Frozen()));
    if (ok && !Storage_Run_Active())
        Requested = true;
    SYS_Exit_Critical(key);
    return ok;
}

void Recording_Observe_Power(uint64_t now, bool powered)
{
    const uint32_t key = SYS_Enter_Critical();
    if (!powered || Sys_Safety_Is_Exporting())
        Good_Since = Last_Good = 0;
    else
    {
        if (!Last_Good || now < Last_Good || now - Last_Good > SYS_HEALTH_STALE_TIMEOUT_US)
            Good_Since = now;
        Last_Good = now;
    }
    SYS_Exit_Critical(key);
}

static bool Valid(const Struct_Run_Meta &m, unsigned bank)
{
    return m.Magic == RunMagic && m.Bank == bank &&
           m.Crc32 == Sys_Fault_Compute_CRC32(&m, offsetof(Struct_Run_Meta, Crc32));
}

static bool Commit(Struct_Run_Meta &m)
{
    m.Magic = RunMagic;
    m.Crc32 = Sys_Fault_Compute_CRC32(&m, offsetof(Struct_Run_Meta, Crc32));
    const uint32_t addr = m.Bank * FAL_SECTOR_SIZE;
    return fal_partition_erase(Meta, addr, FAL_SECTOR_SIZE) == FAL_SECTOR_SIZE &&
           fal_partition_write(Meta, addr, (const uint8_t *) &m, sizeof m) == sizeof m &&
           fal_partition_read(Meta, addr, (uint8_t *) &Verify, sizeof Verify) == sizeof Verify &&
           !memcmp(&Verify, &m, sizeof m);
}

static bool Load_Directory()
{
    Meta = fal_partition_find("run_meta");
    if (!Meta)
        return false;
    bool found = false;
    for (unsigned i = 0; i < 2; ++i)
    {
        if (fal_partition_read(Meta, i * FAL_SECTOR_SIZE, (uint8_t *) &Candidate, sizeof Candidate) !=
            sizeof Candidate)
            return false;
        if (!Valid(Candidate, i))
            continue;
        if (!found || Candidate.Run_Id > Current_Run.Run_Id)
        {
            Previous = Current_Run.Run_Id;
            Current_Run = Candidate;
            found = true;
        }
        else
            Previous = Candidate.Run_Id;
    }
    // 没有目录时直接待机。首个有效运行使用 A，按键导出和普通待机均不写运行目录。
    if (!found)
        Current_Run.Bank = 1;
    return true;
}

bool Recording_Mount_Locked()
{
    __atomic_store_n(&Active, false, __ATOMIC_RELEASE);
    Blackbox_End_Capture();
    Blackbox_Mount_Locked();
    if (Booted)
    {
        Requested = false;
        Good_Since = Last_Good = 0;
    }
    Booted = true;
    Current_Run = {};
    Previous = 0;
    Starting = Error = false;
    if (!Load_Directory() || !Snapshot_Mount_Locked())
    {
        Event_Disable_Locked();
        Sys_Blackbox_Set_Frozen(true);
        Recording_Fail();
        return false;
    }
    Event_Mount_Locked();
    if (!Storage_IO_Ok())
    {
        Recording_Fail();
        return false;
    }
    Sys_Blackbox_Set_Enabled(true);
    return true;
}

static bool Start_Allowed()
{
    const uint64_t now = SYS_Timestamp_Get_Microsecond();
    const uint32_t key = SYS_Enter_Critical();
    const bool powered = Last_Good && Last_Good - Good_Since >= Stable_us && now >= Last_Good &&
                         now - Last_Good <= SYS_HEALTH_STALE_TIMEOUT_US;
    Starting = (Requested || (!Manual && powered)) && !Sys_Safety_Is_Exporting() && Sys_Blackbox_Is_Enabled() &&
               !Sys_Blackbox_Is_Frozen();
    SYS_Exit_Critical(key);
    return Starting;
}

bool Recording_Service_Locked()
{
    if (Storage_Run_Active() || Error || !Start_Allowed())
        return false;
    Candidate = {};
    Candidate.Bank = Current_Run.Bank ^ 1U;
    Candidate.Run_Id = Current_Run.Run_Id + 1;
    Blackbox_Begin_Capture(Candidate);
    const bool mounted = Candidate.Run_Id && Blackbox_Start_Locked(Candidate);
    // 首次建库可能耗时。写目录前必须再次确认主电源，防止拔掉主电后还推进运行编号。
    if (mounted && !Start_Allowed())
    {
        Blackbox_End_Capture();
        return false;
    }
    if (!mounted || !Commit(Candidate))
    {
        Recording_Fail();
        Starting = false;
        Sys_Blackbox_Set_Frozen(true);
        Blackbox_End_Capture();
        return false;
    }
    // 当前目录提交后才允许新采样。事件队列用入队时的 session 区分启动记录。
    Previous = Current_Run.Run_Id;
    Current_Run = Candidate;
    Event_Start_Run_Locked();
    const uint32_t key = SYS_Enter_Critical();
    __atomic_store_n(&Active, true, __ATOMIC_RELEASE);
    Starting = Requested = false;
    SYS_Exit_Critical(key);
    return true;
}
