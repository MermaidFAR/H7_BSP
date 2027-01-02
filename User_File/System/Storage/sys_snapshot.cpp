/**
 * @file    sys_snapshot.cpp
 * @author  zzm
 * @brief   独立变长故障快照环（每次服务最多复制一个已提交的 BB02 波形块）
 */

#include "bb02.h"
#include "storage_internal.h"
#include "sys_blackbox.h"
#include "sys_critical.h"
#include "sys_fault.h"
#include "sys_safety.h"
#include "sys_timestamp.h"
#include <string.h>

namespace
{
constexpr uint32_t Sector = FAL_SECTOR_SIZE;
constexpr uint32_t Sectors = FAL_SNAPSHOT_BYTES / Sector;
constexpr uint32_t Data = 1024U;
constexpr uint32_t History = 1024U;
constexpr uint32_t Magic = 0x32504e53U; // SNP2
constexpr uint32_t Done = 0x32444e45U;  // END2
struct Header
{
    uint32_t Signature, Id, Run, Before_ms, After_ms, Reserved;
    uint64_t Trigger;
    char Reason[36];
    uint32_t Crc32;
};
struct Footer
{
    uint32_t Signature, Id, Bytes, Partial;
    uint64_t First, Last;
    uint32_t Blocks, Crc32;
};
static_assert(sizeof(Header) == 72 && sizeof(Footer) == 40, "snapshot protocol");
struct Entry
{
    uint64_t First, Last;
    uint32_t Addr, Length;
};
STORAGE_D1 Entry Recent[History];
STORAGE_D1 Struct_Snapshot_Info Directory[Sectors];
STORAGE_D1 uint8_t Block[BB02_BLOCK_LIMIT], Verify[BB02_BLOCK_LIMIT];
const struct fal_partition *Part;
uint32_t Head, Depth, Cursor, Sector_Start, Last_Id, Allocated, Next_Seq;
uint32_t Before = 5000, After = 1000, Dropped;
uint64_t Until, Since, Last_Trigger;
Header Request;
Footer Result;
enum Phase
{
    Idle,
    Pending,
    Copy
};
uint32_t State;
bool Write_Error;

bool Read(uint32_t addr, void *data, uint32_t n)
{
    return fal_partition_read(Part, addr, (uint8_t *) data, n) == (int) n;
}

bool Store(uint32_t addr, const void *data, uint32_t n)
{
    const bool ok = n <= sizeof Verify && fal_partition_write(Part, addr, (const uint8_t *) data, n) == (int) n &&
                    Read(addr, Verify, n) && memcmp(Verify, data, n) == 0;
    Write_Error |= !ok;
    return ok;
}

bool Allocate(uint32_t sector)
{
    if (fal_partition_erase(Part, sector * Sector, Sector) != (int) Sector)
        return false;
    const uint32_t key = SYS_Enter_Critical();
    Directory[sector].Id = 0;
    SYS_Exit_Critical(key);
    ++Allocated;
    return true;
}

void Publish(unsigned sector, const Header &h, const Footer &f)
{
    Struct_Snapshot_Info info = {};
    info.Id = h.Id;
    info.Trigger_us = h.Trigger;
    info.Run_Id = h.Run;
    info.Bytes = f.Bytes;
    info.Partial = f.Partial || !f.Blocks;
    memcpy(info.Reason, h.Reason, 32);
    SYS_Atomic_Copy_Bytes(&Directory[sector], &info, sizeof(info));
}

bool Trigger(const char *reason, uint64_t now)
{
    if (!reason || !*reason || !Storage_Run_Active() || !Sys_Blackbox_Is_Enabled() || Sys_Blackbox_Is_Frozen() ||
        Sys_Safety_Is_Exporting())
        return false;
    const size_t length = strnlen(reason, 33);
    if (length > 32)
        return false;
    for (size_t i = 0; i < length; ++i)
        if ((uint8_t) reason[i] < 32 || reason[i] == 127)
            return false;
    Header h = {};
    memcpy(h.Reason, reason, length);
    h.Signature = Magic;
    h.Trigger = now;
    h.Run = Storage_Run_Id();
    const uint32_t key = SYS_Enter_Critical();
    const bool accepted =
        !Snapshot_Is_Busy() && (!Last_Trigger || (now >= Last_Trigger && now - Last_Trigger >= 1000000U));
    if (accepted)
    {
        h.Id = Last_Id + 1;
        h.Before_ms = Before;
        h.After_ms = After;
        Request = h;
        Last_Trigger = now;
        __atomic_store_n(&State, Pending, __ATOMIC_RELEASE);
    }
    else
        ++Dropped;
    SYS_Exit_Critical(key);
    return accepted;
}

bool Begin()
{
    Result = {};
    Result.Signature = Done;
    Result.Id = Request.Id;
    Since = Request.Trigger > Request.Before_ms * 1000ULL ? Request.Trigger - Request.Before_ms * 1000ULL : 0;
    Until = Request.Trigger + Request.After_ms * 1000ULL;
    Next_Seq = 0;
    Cursor = Head - Depth;
    if (Request.Trigger < Request.Before_ms * 1000ULL)
        Result.Partial = 1;
    Allocated = 0;
    Request.Crc32 = Sys_Fault_Compute_CRC32(&Request, offsetof(Header, Crc32));
    if (!Allocate(Sector_Start) || !Store(Sector_Start * Sector, &Request, sizeof Request) ||
        !Store(Sector_Start * Sector + 256, &Recording_Meta(), sizeof(Struct_Run_Meta)))
        return false;
    Last_Id = Request.Id;
    __atomic_store_n(&State, Copy, __ATOMIC_RELEASE);
    return true;
}

bool Finish()
{
    const uint64_t period = 1000000U / Recording_Meta().Rate;
    Result.Partial |= !Result.Blocks || Result.First > Since + period || Result.Last + period < Until;
    Result.Crc32 = Sys_Fault_Compute_CRC32(&Result, offsetof(Footer, Crc32));
    if (!Store(Sector_Start * Sector + 128, &Result, sizeof Result))
        return false;
    Publish(Sector_Start, Request, Result);
    Sector_Start = (Sector_Start + Allocated) % Sectors;
    __atomic_store_n(&State, Idle, __ATOMIC_RELEASE);
    return true;
}

bool Copy_One()
{
    if (Head - Cursor > Depth)
    {
        Result.Partial = 1;
        Cursor = Head - Depth;
    }
    while (Cursor != Head && Recent[Cursor % History].Last < Since)
        ++Cursor;
    if (Cursor == Head)
    {
        if (SYS_Timestamp_Get_Microsecond() < Until ||
            (Blackbox_Pending_Through(Until) && !Sys_Blackbox_Is_Frozen()))
            return false;
        return Finish();
    }
    const Entry &e = Recent[Cursor % History];
    if (e.First > Until)
        return Finish();
    ++Cursor;
    if (Data + Result.Bytes + e.Length > FAL_SNAPSHOT_BYTES)
    {
        Result.Partial = 1;
        return Finish();
    }
    const struct fal_partition *source = fal_partition_find(Storage_Run_Bank() ? "wave_b" : "wave_a");
    Struct_BB02_Block info;
    if (!source)
    {
        Write_Error = true;
        return false;
    }
    if (fal_partition_read(source, e.Addr, Block, e.Length) != (int) e.Length)
        return false;
    if (!BB02_Decode(Block, e.Length, &info) || info.Run_Id != Request.Run || info.First_us != e.First ||
        info.Last_us != e.Last)
    {
        Result.Partial = 1;
        return true;
    }
    if (Result.Blocks && Next_Seq != info.First_Seq)
        Result.Partial = 1;
    Next_Seq = info.First_Seq + info.Count;
    uint32_t offset = Data + Result.Bytes;
    if (offset + e.Length > Allocated * Sector && !Allocate((Sector_Start + Allocated) % Sectors))
        return false;
    const uint32_t addr = (Sector_Start * Sector + offset) % FAL_SNAPSHOT_BYTES;
    const uint32_t first = e.Length < FAL_SNAPSHOT_BYTES - addr ? e.Length : FAL_SNAPSHOT_BYTES - addr;
    if (!Store(addr, Block, first) || (first < e.Length && !Store(0, Block + first, e.Length - first)))
        return false;
    if (!Result.Blocks)
        Result.First = e.First;
    ++Result.Blocks;
    Result.Last = e.Last;
    Result.Bytes += e.Length;
    return true;
}
} // namespace

void Snapshot_Reset_History()
{
    Head = Depth = 0;
}

bool Snapshot_Mount_Locked()
{
    Part = fal_partition_find("snapshot");
    if (!Part)
        return false;
    State = Idle;
    Last_Id = Sector_Start = Dropped = 0;
    Last_Trigger = 0;
    memset(Directory, 0, sizeof Directory);
    for (unsigned sector = 0; sector < Sectors; ++sector)
    {
        Header h;
        Footer f;
        if (!Read(sector * Sector, &h, sizeof h))
            return false;
        if (h.Signature != Magic || !h.Id || h.Crc32 != Sys_Fault_Compute_CRC32(&h, offsetof(Header, Crc32)))
            continue;
        if (!Read(sector * Sector + 128, &f, sizeof f))
            return false;
        if (f.Signature != Done || f.Id != h.Id || f.Bytes > FAL_SNAPSHOT_BYTES - Data ||
            f.Crc32 != Sys_Fault_Compute_CRC32(&f, offsetof(Footer, Crc32)))
            f = {};
        Publish(sector, h, f);
        if (h.Id > Last_Id)
        {
            Last_Id = h.Id;
            Sector_Start = (sector + (Data + f.Bytes + Sector - 1) / Sector) % Sectors;
        }
    }
    return true;
}

bool Sys_Snapshot_Get(uint32_t index, Struct_Snapshot_Info *out)
{
    if (!out || index >= Sectors)
        return false;
    uint32_t start = Sector_Start;
    for (unsigned n = 1; n <= Sectors; ++n)
    {
        const Struct_Snapshot_Info &item = Directory[(start + Sectors - n) % Sectors];
        if (!item.Id || index--)
            continue;
        SYS_Atomic_Copy_Bytes(out, &item, sizeof(item));
        return out->Id != 0;
    }
    return false;
}

bool Sys_Snapshot_Find_Health(uint32_t run_id, uint64_t trigger_us, Struct_Snapshot_Info *out)
{
    if (!run_id || !out)
        return false;
    for (unsigned i = 0; i < Sectors; ++i)
    {
        const Struct_Snapshot_Info &item = Directory[i];
        // 先筛掉空槽和其他运行，原子读取时间戳。只为命中的候选项复制整条记录。
        if (!item.Id || item.Run_Id != run_id || SYS_Atomic_Copy(item.Trigger_us) != trigger_us)
            continue;
        // 环形目录可能在筛选后复用该槽，最终只依据同一份快照判断。
        const Struct_Snapshot_Info candidate = SYS_Atomic_Copy(item);
        if (candidate.Id && candidate.Run_Id == run_id && candidate.Trigger_us == trigger_us &&
            strcmp(candidate.Reason, "HEALTH_STOP") == 0)
        {
            *out = candidate;
            return true;
        }
    }
    return false;
}

void Snapshot_Append_Block(uint32_t addr, uint32_t length, uint64_t first, uint64_t last)
{
    Recent[Head++ % History] = {first, last, addr, length};
    if (Depth < History)
        ++Depth;
}

bool Snapshot_Is_Busy()
{
    return __atomic_load_n(&State, __ATOMIC_ACQUIRE) != Idle;
}
uint32_t Snapshot_Dropped()
{
    return Dropped;
}

bool Sys_Blackbox_Set_Window(uint32_t before_ms, uint32_t after_ms)
{
    // 最高 1000 Hz，全通道 4 B，每帧 72 B 加块开销，留出跨窗口边界的整块。
    if (before_ms > 10000 || after_ms > 10000 || !(before_ms + after_ms) || before_ms + after_ms > 12000)
        return false;
    const uint32_t key = SYS_Enter_Critical();
    const bool ok = !Snapshot_Is_Busy();
    if (ok)
    {
        Before = before_ms;
        After = after_ms;
    }
    SYS_Exit_Critical(key);
    return ok;
}

bool Sys_Blackbox_Trigger(const char *reason)
{
    return Trigger(reason, SYS_Timestamp_Get_Microsecond());
}
void Snapshot_Trigger_Health(uint64_t now)
{
    Trigger("HEALTH_STOP", now);
}

bool Snapshot_Force_Flush(uint64_t first, uint64_t now)
{
    const uint32_t state = __atomic_load_n(&State, __ATOMIC_ACQUIRE);
    return state == Pending || (state == Copy && now >= Until && first <= Until);
}

bool Snapshot_Service_Locked()
{
    const uint32_t state = __atomic_load_n(&State, __ATOMIC_ACQUIRE);
    if (state == Idle)
        return false;
    Write_Error = false;
    const bool progress = state == Pending ? Begin() : Copy_One();
    if (!progress && (Write_Error || !Storage_IO_Ok()))
    {
        ++Dropped;
        Sector_Start = (Sector_Start + Allocated) % Sectors;
        __atomic_store_n(&State, Idle, __ATOMIC_RELEASE);
    }
    return progress;
}
