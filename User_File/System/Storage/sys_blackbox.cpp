/**
 * @file    sys_blackbox.cpp
 * @author  zzm
 * @brief   单生产者环形队列与 A/B 双区 FlashDB 波形写入
 */

#include "sys_blackbox.h"
#include "bb02.h"
#include "storage_internal.h"
#include "sys_profile.h"
#include "sys_timestamp.h"
#include "sys_safety.h"
#include <string.h>

static constexpr uint32_t Mask = SYS_BLACKBOX_CAPACITY - 1U;
static STORAGE_D1 Struct_BB02_Sample Ring[SYS_BLACKBOX_CAPACITY];
static STORAGE_D1 struct fdb_tsdb TS;
static STORAGE_D1 uint8_t Buffer[FAL_SECTOR_SIZE];
static_assert(sizeof(Ring) == 40960U && (SYS_BLACKBOX_CAPACITY & Mask) == 0U, "SPSC capacity");
static_assert(__atomic_always_lock_free(4, nullptr), "Lock-free counters required");
static uint32_t Head, Tail, Dropped, High_Water, Flushed, Used, Next_Seq;
static uint64_t Types;
static bool Writable;

bool Sys_Blackbox_Is_Protected()
{
    const Struct_Recording_Status state = Sys_Recording_Status();
    return state.Error || (!state.Active && state.Run_Id);
}

bool Sys_Blackbox_Is_Held()
{
    return Sys_Blackbox_Is_Protected();
}

bool Blackbox_Release_Locked()
{
    const Struct_Recording_Status run = Sys_Recording_Status();
    if (run.Error)
        return false;
    Sys_Blackbox_Set_Frozen(false);
    return true;
}

bool Blackbox_Push_Sample(const Struct_BB02_Sample &frame)
{
    if (!Storage_Run_Active() || !Sys_Blackbox_Is_Enabled() || Sys_Blackbox_Is_Frozen() ||
        Sys_Safety_Is_Exporting())
        return false;
    const uint32_t head = __atomic_load_n(&Head, __ATOMIC_RELAXED);
    const uint32_t depth = head - __atomic_load_n(&Tail, __ATOMIC_ACQUIRE);
    const uint32_t seq = Next_Seq++;
    if (depth >= SYS_BLACKBOX_CAPACITY)
    {
        __atomic_fetch_add(&Dropped, 1U, __ATOMIC_RELAXED);
        return false;
    }
    Struct_BB02_Sample &slot = Ring[head & Mask];
    slot = frame;
    slot.Seq = seq;
    if (depth + 1U > __atomic_load_n(&High_Water, __ATOMIC_RELAXED))
        __atomic_store_n(&High_Water, depth + 1U, __ATOMIC_RELAXED);
    __atomic_store_n(&Head, head + 1U, __ATOMIC_RELEASE);
    return true;
}

// 保留旧版手工提交 float 帧的入口，禁止按新类型重解释旧值。
bool Sys_Blackbox_Push(const Struct_Sys_Blackbox_Frame *frame)
{
    if (!frame || !Storage_Run_Active() || frame->Channel_Mask & ~0x7ffU || frame->Flags & ~15U)
        return false;
    Struct_BB02_Sample out = {};
    out.Timestamp_us = frame->Timestamp_us;
    out.Channel_Mask = frame->Channel_Mask;
    out.Flags = frame->Flags;
    for (unsigned i = 0; i < SYS_BLACKBOX_CHANNEL_COUNT; ++i)
        if ((out.Channel_Mask & (1U << i)) && ((Types >> (i * 4)) & 15U) != BB02_TYPE_FLOAT32)
            return false;
    memcpy(out.Raw_Data, frame->Values, sizeof(frame->Values));
    return Blackbox_Push_Sample(out);
}

void Sys_Blackbox_Get_Stats(Struct_Sys_Blackbox_Stats *out)
{
    if (!out)
        return;
    out->Pushed_Count = __atomic_load_n(&Head, __ATOMIC_ACQUIRE);
    out->Flushed_Count = __atomic_load_n(&Flushed, __ATOMIC_RELAXED);
    out->Dropped_Count = __atomic_load_n(&Dropped, __ATOMIC_RELAXED);
    out->Ring_High_Water = __atomic_load_n(&High_Water, __ATOMIC_RELAXED);
    out->TSDB_Used_Bytes = __atomic_load_n(&Used, __ATOMIC_RELAXED);
    out->Frozen = Sys_Blackbox_Is_Frozen();
    out->Enabled = Sys_Blackbox_Is_Enabled();
    out->Protected = Sys_Blackbox_Is_Protected();
    out->Hold_Error = Sys_Recording_Status().Error;
}

static void Update_Usage()
{
    const uint32_t size = TS.parent.max_size;
    const uint32_t full = (TS.cur_sec.addr + size - TS.parent.oldest_addr) % size;
    const uint32_t current =
        TS.cur_sec.status == FDB_SECTOR_STORE_EMPTY ? 0U : TS.parent.sec_size - (uint32_t) TS.cur_sec.remain;
    __atomic_store_n(&Used, full + current, __ATOMIC_RELAXED);
}

static fdb_time_t Clock()
{
    return (fdb_time_t) SYS_Timestamp_Get_Microsecond();
}

static bool Mount_TS(const char *part, bool protect)
{
    memset(&TS, 0, sizeof TS);
    fdb_tsdb_control(&TS, FDB_TSDB_CTRL_SET_NOT_FORMAT, &protect);
    return fdb_tsdb_init(&TS, "blackbox", part, Clock, BB02_BLOCK_LIMIT, nullptr) == FDB_NO_ERR && Storage_IO_Ok();
}

// 第一次使用时，旧单区 TSDB 内的物理索引不能直接用于 A/B 分区。
// 仅回收本次选中的区，空白扇区不需要再擦一次。
static bool Prepare_New_Bank(const char *name)
{
    const struct fal_partition *part = fal_partition_find(name);
    if (!part)
        return false;
    for (uint32_t addr = 0; addr < part->len; addr += sizeof Buffer)
    {
        if (fal_partition_read(part, addr, Buffer, sizeof Buffer) != sizeof Buffer)
            return false;
        for (unsigned i = 0; i < sizeof(Buffer) / sizeof(Buffer[0]); ++i)
        {
            if (Buffer[i] == 0xffU)
                continue;
            if (fal_partition_erase(part, addr, FAL_SECTOR_SIZE) != FAL_SECTOR_SIZE)
                return false;
            break;
        }
    }
    return true;
}

bool Blackbox_Mount_Locked()
{
    Writable = false;
    Sys_Blackbox_Set_Frozen(false);
    Head = Tail = Dropped = Flushed = High_Water = Used = 0;
    Next_Seq = 1U;
    Types = 0;
    Snapshot_Reset_History();
    return true;
}

bool Blackbox_Start_Locked(const Struct_Run_Meta &meta)
{
    const char *name = meta.Bank ? "wave_b" : "wave_a";
    if (meta.Run_Id <= 2U)
    {
        if (!Prepare_New_Bank(name))
            return false;
        Storage_Skip_Blank_Erase(true);
        const bool ok = Mount_TS(name, false);
        Storage_Skip_Blank_Erase(false);
        if (!ok)
            return false;
    }
    else if (!Mount_TS(name, true))
        return false;
    if (TS.cur_sec.addr >= TS.parent.max_size)
        return false;
    Types = 0;
    for (unsigned i = 0; i < BB02_CHANNEL_COUNT; ++i)
        Types |= (uint64_t) meta.Channel[i].Type << (4 * i);
    Update_Usage();
    Writable = true;
    return true;
}

bool Blackbox_Pending_Through(uint64_t until)
{
    const uint32_t tail = __atomic_load_n(&Tail, __ATOMIC_RELAXED);
    return tail != __atomic_load_n(&Head, __ATOMIC_ACQUIRE) && Ring[tail & Mask].Timestamp_us <= until;
}

bool Blackbox_Flush_Locked()
{
    const uint32_t tail = __atomic_load_n(&Tail, __ATOMIC_RELAXED);
    uint32_t count = __atomic_load_n(&Head, __ATOMIC_ACQUIRE) - tail;
    if (!Writable || !count || Sys_Blackbox_Is_Frozen())
        return false;
    const uint32_t index = tail & Mask;
    const uint64_t now = SYS_Timestamp_Get_Microsecond();
    const uint64_t first = Ring[index].Timestamp_us;
    // 常规刷写阈值为 40 帧或 40 ms。快照催刷和停录可提前处理，写完时间还取决于调度和 Flash。
    if (count < 40 && Sys_Blackbox_Is_Enabled() && !Snapshot_Force_Flush(first, now) && now >= first &&
        now - first < 40000 && Ring[(tail + count - 1) & Mask].Timestamp_us - first < 40000)
        return false;
    if (count > SYS_BLACKBOX_CAPACITY - index)
        count = SYS_BLACKBOX_CAPACITY - index;

    uint32_t consumed = 0;
    const uint32_t start = Sys_Profile_Begin();
    const uint32_t length = BB02_Encode(Buffer, Storage_Run_Id(), Types, &Ring[index], count, &consumed);
    struct fdb_blob blob;
    const fdb_time_t stamp =
        TS.last_time < INT64_MAX ? ((fdb_time_t) first > TS.last_time ? (fdb_time_t) first : TS.last_time + 1) : 0;
    if (!length || !stamp ||
        fdb_tsl_append_with_ts(&TS, fdb_blob_make(&blob, Buffer, length), stamp) != FDB_NO_ERR || !Storage_IO_Ok())
    {
        Writable = false;
        Sys_Blackbox_Set_Frozen(true);
        Recording_Fail();
        return false;
    }
    // 当前 FlashDB 变长 blob 由扇区末尾倒排，成功提交后 empty_data 指向刚写完的块。
    Snapshot_Append_Block(TS.cur_sec.empty_data, length, first, Ring[index + consumed - 1].Timestamp_us);
    Update_Usage();
    Sys_Profile_End(SYS_PROFILE_SLOT_STORAGE_FLUSH, start, consumed * (1000000U / Recording_Meta().Rate));
    __atomic_store_n(&Tail, tail + consumed, __ATOMIC_RELEASE);
    __atomic_store_n(&Flushed, Flushed + consumed, __ATOMIC_RELAXED);
    return true;
}

bool Blackbox_Clear_Locked()
{
    if (!Storage_Run_Active() || Snapshot_Is_Busy() || !TS.parent.init_ok)
        return false;
    Sys_Blackbox_Set_Frozen(true);
    Writable = false;
    fdb_tsl_clean(&TS);
    if (!Storage_IO_Ok())
    {
        Recording_Fail();
        return false;
    }
    __atomic_store_n(&Tail, __atomic_load_n(&Head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
    Update_Usage();
    Snapshot_Reset_History();
    Writable = true;
    Recording_Reset_Error();
    Sys_Blackbox_Set_Frozen(false);
    return true;
}

bool Sys_Blackbox_Clear()
{
    if (!Storage_Try_Lock())
        return false;
    const bool ok = Blackbox_Clear_Locked();
    Storage_Unlock();
    return ok;
}
