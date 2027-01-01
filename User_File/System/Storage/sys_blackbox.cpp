/**
 * @file    sys_blackbox.cpp
 * @author  zzm
 * @brief   SPSC 发布协议和批量 TSDB 持久化
 */

#include "sys_blackbox.h"
#include "storage_internal.h"
#include "sys_profile.h"
#include "sys_timestamp.h"
#include <string.h>

static constexpr uint32_t Mask = SYS_BLACKBOX_CAPACITY - 1U;
// 每扇区容纳两个完整批次及其索引，每条 TSL 包含 1 至 30 个连续 BB01 帧。
static constexpr uint32_t Batch = 30U;
static STORAGE_D1 Struct_Sys_Blackbox_Frame Ring[SYS_BLACKBOX_CAPACITY];
static STORAGE_D1 Struct_Sys_Blackbox_Frame Last;
static STORAGE_D1 struct fdb_tsdb TS;
static STORAGE_D1 uint8_t Sector[FAL_SECTOR_SIZE];
static_assert(sizeof(Ring) == 32768U && (SYS_BLACKBOX_CAPACITY & Mask) == 0U, "SPSC capacity");
static_assert(__atomic_always_lock_free(4, nullptr), "Lock-free counters required");

static uint32_t Head, Tail, Dropped, High_Water, Flushed, Used;
static uint32_t First_Seq;
static bool Frozen, Enabled;
static bool Writable;

bool Sys_Blackbox_Push(const Struct_Sys_Blackbox_Frame *frame)
{
    if (frame == nullptr || !__atomic_load_n(&Enabled, __ATOMIC_ACQUIRE) || Sys_Blackbox_Is_Frozen())
    {
        return false;
    }
    const uint32_t head = __atomic_load_n(&Head, __ATOMIC_RELAXED);
    // Cortex-M7 的 acquire/release 分别在读后、写前发出 DMB。仅生产者修改 Head。
    const uint32_t depth = head - __atomic_load_n(&Tail, __ATOMIC_ACQUIRE);
    if (depth >= SYS_BLACKBOX_CAPACITY)
    {
        __atomic_store_n(&Dropped, __atomic_load_n(&Dropped, __ATOMIC_RELAXED) + 1U, __ATOMIC_RELAXED);
        return false;
    }
    Struct_Sys_Blackbox_Frame &slot = Ring[head & Mask];
    slot = *frame;
    slot.Magic = SYS_BLACKBOX_MAGIC;
    slot.Seq = First_Seq + head;
    if (depth + 1U > __atomic_load_n(&High_Water, __ATOMIC_RELAXED))
    {
        __atomic_store_n(&High_Water, depth + 1U, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&Head, head + 1U, __ATOMIC_RELEASE);
    return true;
}

void Sys_Blackbox_Set_Enabled(bool enabled)
{
    __atomic_store_n(&Enabled, enabled, __ATOMIC_RELEASE);
}

void Sys_Blackbox_Set_Frozen(bool frozen)
{
    __atomic_store_n(&Frozen, frozen, __ATOMIC_RELEASE);
}

bool Sys_Blackbox_Is_Frozen(void)
{
    return __atomic_load_n(&Frozen, __ATOMIC_ACQUIRE);
}

void Sys_Blackbox_Get_Stats(Struct_Sys_Blackbox_Stats *out)
{
    if (out != nullptr)
    {
        out->Pushed_Count = __atomic_load_n(&Head, __ATOMIC_ACQUIRE);
        out->Flushed_Count = __atomic_load_n(&Flushed, __ATOMIC_RELAXED);
        out->Dropped_Count = __atomic_load_n(&Dropped, __ATOMIC_RELAXED);
        out->Ring_High_Water = __atomic_load_n(&High_Water, __ATOMIC_RELAXED);
        out->TSDB_Used_Bytes = __atomic_load_n(&Used, __ATOMIC_RELAXED);
        out->Frozen = Sys_Blackbox_Is_Frozen();
        out->Enabled = __atomic_load_n(&Enabled, __ATOMIC_ACQUIRE);
    }
}

static void Update_Usage(void)
{
    const uint32_t size = TS.parent.max_size;
    const uint32_t full = (TS.cur_sec.addr + size - TS.parent.oldest_addr) % size;
    const uint32_t current = TS.cur_sec.status == FDB_SECTOR_STORE_EMPTY ? 0U : TS.parent.sec_size - (uint32_t) TS.cur_sec.remain;
    __atomic_store_n(&Used, full + current, __ATOMIC_RELAXED);
}

static fdb_time_t Clock(void)
{
    return (fdb_time_t) SYS_Timestamp_Get_Microsecond();
}

static bool Read_Last(fdb_tsl_t tsl, void *)
{
    if (tsl->status != FDB_TSL_WRITE || tsl->log_len < sizeof(Last) ||
        tsl->log_len > Batch * sizeof(Last) || tsl->log_len % sizeof(Last) != 0U)
    {
        return false;
    }
    struct fdb_blob blob;
    fdb_tsl_to_blob(tsl, fdb_blob_make(&blob, &Last, sizeof(Last)));
    blob.saved.addr += tsl->log_len - sizeof(Last);
    return fdb_blob_read(&TS.parent, &blob) == sizeof(Last) && Last.Magic == SYS_BLACKBOX_MAGIC;
}

static bool Mount_TS(bool protect)
{
    memset(&TS, 0, sizeof(TS));
    fdb_tsdb_control(&TS, FDB_TSDB_CTRL_SET_NOT_FORMAT, &protect);
    return fdb_tsdb_init(&TS, "blackbox", "blackbox_tsdb", Clock, Batch * sizeof(Last), nullptr) == FDB_NO_ERR &&
           Storage_IO_Ok();
}

static bool Erased_Partition(void)
{
    const struct fal_partition *part = fal_partition_find("blackbox_tsdb");
    for (uint32_t addr = 0; part != nullptr && addr < part->len; addr += sizeof(Sector))
    {
        if (fal_partition_read(part, addr, Sector, sizeof(Sector)) != (int) sizeof(Sector))
        {
            return false;
        }
        for (size_t i = 0; i < sizeof(Sector); i++)
        {
            if (Sector[i] != 0xffU)
            {
                return false;
            }
        }
    }
    return part != nullptr;
}

bool Blackbox_Mount_Locked(void)
{
    Writable = false;
    Sys_Blackbox_Set_Frozen(true);
    Head = Tail = Dropped = Flushed = High_Water = Used = 0U;
    First_Seq = 1U;
    // 上游在单个扇区头损坏时会格式化整个库，仅空白芯片允许自动格式化。
    if (!Mount_TS(true) && (!Storage_IO_Ok() || !Erased_Partition() || !Mount_TS(false)))
    {
        return false;
    }
    memset(&Last, 0, sizeof(Last));
    if (TS.last_time > 0 && TS.cur_sec.addr < TS.parent.max_size)
    {
        fdb_tsl_iter_reverse(&TS, Read_Last, nullptr);
    }
    if (!Storage_IO_Ok() || TS.cur_sec.addr >= TS.parent.max_size)
    {
        return false;
    }
    Writable = true;
    First_Seq = Last.Seq + 1U;
    Sys_Blackbox_Set_Frozen((Last.Flags & SYS_BLACKBOX_CRASH_ANCHOR) != 0U);
    Update_Usage();
    return true;
}

static bool Append(const Struct_Sys_Blackbox_Frame *frames, uint32_t count)
{
    struct fdb_blob blob;
    // 跨重启保持索引单调，帧内保留原始开机微秒数。
    if (TS.last_time == INT64_MAX)
    {
        Writable = false;
        Sys_Blackbox_Set_Frozen(true);
        return false;
    }
    const fdb_time_t sample = (fdb_time_t) frames[0].Timestamp_us;
    const fdb_time_t stamp = sample > TS.last_time ? sample : TS.last_time + 1;
    if (fdb_tsl_append_with_ts(&TS, fdb_blob_make(&blob, frames, count * sizeof(*frames)), stamp) != FDB_NO_ERR ||
        !Storage_IO_Ok())
    {
        Writable = false;
        Sys_Blackbox_Set_Frozen(true);
        return false;
    }
    Update_Usage();
    return true;
}

bool Blackbox_Anchor_Locked(uint64_t timestamp_us)
{
    memset(&Last, 0, sizeof(Last));
    Last.Magic = SYS_BLACKBOX_MAGIC;
    Last.Seq = First_Seq++;
    Last.Timestamp_us = timestamp_us;
    Last.Flags = SYS_BLACKBOX_CRASH_ANCHOR;
    Sys_Blackbox_Set_Frozen(true);
    return Append(&Last, 1U);
}

bool Blackbox_Flush_Locked(void)
{
    const uint32_t tail = __atomic_load_n(&Tail, __ATOMIC_RELAXED);
    uint32_t count = __atomic_load_n(&Head, __ATOMIC_ACQUIRE) - tail;
    if (!Writable || count == 0U || Sys_Blackbox_Is_Frozen())
    {
        return false;
    }
    const uint32_t index = tail & Mask;
    if (count > Batch)
    {
        count = Batch;
    }
    if (count > SYS_BLACKBOX_CAPACITY - index)
    {
        count = SYS_BLACKBOX_CAPACITY - index;
    }
    const uint32_t start = Sys_Profile_Begin();
    const bool ok = Append(&Ring[index], count);
    Sys_Profile_End(SYS_PROFILE_SLOT_STORAGE_FLUSH, start, count * 2000U);
    if (ok)
    {
        __atomic_store_n(&Tail, tail + count, __ATOMIC_RELEASE);
        __atomic_store_n(&Flushed, __atomic_load_n(&Flushed, __ATOMIC_RELAXED) + count, __ATOMIC_RELAXED);
    }
    return ok;
}

bool Blackbox_Clear_Locked(void)
{
    Sys_Blackbox_Set_Frozen(true);
    const bool recovering = !Writable;
    Writable = false;
    if (TS.parent.init_ok)
    {
        fdb_tsl_clean(&TS);
    }
    else if (!Mount_TS(false))
    {
        return false;
    }
    else if (TS.last_time != 0)
    {
        fdb_tsl_clean(&TS);
    }
    if (!Storage_IO_Ok())
    {
        return false;
    }
    __atomic_store_n(&Tail, __atomic_load_n(&Head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
    Update_Usage();
    Writable = true;
    if (recovering)
    {
        Sys_Blackbox_Set_Enabled(true);
    }
    Sys_Blackbox_Set_Frozen(false);
    return true;
}

bool Sys_Blackbox_Clear(void)
{
    if (!Storage_Try_Lock())
    {
        return false;
    }
    const bool ok = Blackbox_Clear_Locked();
    Storage_Unlock();
    return ok;
}
