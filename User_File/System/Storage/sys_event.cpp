/**
 * @file    sys_event.cpp
 * @author  zzm
 * @brief   EV02 持久化事件环（双运行区与独立启动区，扇区内追加并按最旧扇区回绕）
 */

#include "sys_event.h"
#include "storage_internal.h"
#include "sys_critical.h"
#include "sys_fault.h"
#include "sys_health.h"
#include "sys_timestamp.h"
#include <string.h>

Class_Sys_Event SYS_Event;

namespace
{
constexpr uint32_t Magic = 0x32305645U;
constexpr unsigned Bytes = sizeof(Struct_Sys_Event);
constexpr unsigned TextOffset = offsetof(Struct_Sys_Event, Id);
constexpr unsigned ArgumentOffset = TextOffset + 32;
static_assert(TextOffset == 16 && ArgumentOffset + 4 == offsetof(Struct_Sys_Event, Type), "EV02 text layout");
constexpr unsigned Slots = FAL_EVENT_BYTES / 2 / Bytes;
constexpr unsigned Sector = FAL_SECTOR_SIZE / Bytes;
constexpr unsigned Startup = FAL_STARTUP_BYTES / Bytes;
constexpr unsigned Depth = SYS_HEALTH_MAX_DEVICES + 16U;
static_assert(Slots % Sector == 0 && Startup % Sector == 0, "EV02 layout");

struct Log
{
    const struct fal_partition *Part;
    unsigned Base, Size;
    uint32_t *Seq;
    Struct_Sys_Event_Stats Stats;
    Struct_Sys_Event Last, Fault;
    uint32_t Next;
};

STORAGE_D1 Log Logs[3];
STORAGE_D1 uint32_t Sequences[Slots * 2 + Startup];
STORAGE_D1 Struct_Sys_Event Queue[Depth], Buffer[16];
unsigned Head, Tail, Dropped;
bool Mounted, Enabled;
constexpr unsigned BootLog = 2;

Log &Select(Enum_Event_View view)
{
    if (view == SYS_EVENT_STARTUP || !Storage_Run_Id())
        return Logs[BootLog];
    return Logs[Storage_Run_Bank() ^ (view == SYS_EVENT_PREVIOUS && Storage_Run_Active() ? 1U : 0U)];
}

bool Fault(const Struct_Sys_Event &e)
{
    return e.Kind == SYS_EVENT_ERROR ||
           (e.Kind >= SYS_EVENT_BOARD && e.Kind <= SYS_EVENT_OPTIONAL && e.Current >= HEALTH_OFFLINE);
}

bool Valid(const Struct_Sys_Event &e)
{
    if (e.Magic != Magic || !e.Sequence || e.Kind > SYS_EVENT_ERROR ||
        e.Crc32 != Sys_Fault_Compute_CRC32(&e, offsetof(Struct_Sys_Event, Crc32)))
        return false;
    if (e.Kind >= SYS_EVENT_INFO)
        return e.Type && e.Type <= 32 && e.Previous <= 1;
    return !e.Name[sizeof(e.Name) - 1] && !e.Bus[sizeof(e.Bus) - 1];
}

bool Blank(const Struct_Sys_Event &e)
{
    const uint8_t *p = (const uint8_t *) &e;
    for (unsigned i = 0; i < Bytes; ++i)
        if (p[i] != 0xff)
            return false;
    return true;
}

void Remember(Log &log, unsigned slot, const Struct_Sys_Event &item)
{
    log.Seq[slot] = item.Sequence;
    ++log.Stats.Saved;
    log.Stats.Remaining = log.Size - log.Stats.Saved;
    if (item.Sequence > log.Last.Sequence)
        log.Last = item;
    if (Fault(item) && item.Sequence > log.Fault.Sequence)
        log.Fault = item;
}

bool Scan(Log &log, unsigned index, uint32_t run)
{
    log = {};
    log.Part = fal_partition_find(index == BootLog ? "startup_log" : "event_log");
    log.Size = index == BootLog ? Startup : Slots;
    log.Base = index == 1 ? Slots * Bytes : 0;
    log.Seq = Sequences + index * Slots;
    memset(log.Seq, 0, log.Size * sizeof(*log.Seq));
    log.Stats.Session = run;
    log.Stats.Remaining = log.Size;
    log.Next = 1;
    if (!log.Part)
        return false;
    if (run || index == BootLog)
    {
        for (unsigned i = 0; i < log.Size; i += 16)
        {
            if (fal_partition_read(log.Part, log.Base + i * Bytes, (uint8_t *) Buffer, sizeof Buffer) !=
                sizeof Buffer)
                return false;
            for (unsigned j = 0; j < 16; ++j)
            {
                const Struct_Sys_Event &e = Buffer[j];
                if (Blank(e))
                    continue;
                if (!Valid(e) || (e.Sequence - 1) % log.Size != i + j)
                {
                    ++log.Stats.Invalid;
                    continue;
                }
                if (e.Session == run)
                    Remember(log, i + j, e);
            }
        }
        log.Next = log.Last.Sequence + 1U;
    }
    log.Stats.Ready = true;
    return true;
}

bool Prepare(Log &log)
{
    // 半写的槽不可重新编程。每跨过一个扇区边界才允许擦除，最多探测一个扇区。
    while (log.Next)
    {
        const unsigned slot = (log.Next - 1) % log.Size;
        if (slot % Sector == 0)
        {
            if (fal_partition_erase(log.Part, log.Base + slot * Bytes, FAL_SECTOR_SIZE) != FAL_SECTOR_SIZE)
                return false;
            const uint32_t key = SYS_Enter_Critical();
            for (unsigned i = slot; i < slot + Sector; ++i)
            {
                if (!log.Seq[i])
                    continue;
                if (log.Seq[i] == log.Fault.Sequence)
                    log.Fault = {};
                if (log.Seq[i] == log.Last.Sequence)
                    log.Last = {};
                --log.Stats.Saved;
                log.Seq[i] = 0;
            }
            log.Stats.Remaining = log.Size - log.Stats.Saved;
            SYS_Exit_Critical(key);
            return true;
        }
        Struct_Sys_Event record;
        if (fal_partition_read(log.Part, log.Base + slot * Bytes, (uint8_t *) &record, Bytes) != Bytes)
            return false;
        if (Blank(record))
            return true;
        ++log.Next;
    }
    return false;
}

bool Write(Log &log, Struct_Sys_Event item)
{
    if (!log.Stats.Ready || !Prepare(log))
        return false;
    const unsigned slot = (log.Next - 1) % log.Size;
    item.Sequence = log.Next;
    item.Magic = Magic;
    item.Crc32 = Sys_Fault_Compute_CRC32(&item, offsetof(Struct_Sys_Event, Crc32));
    Struct_Sys_Event verify;
    if (fal_partition_write(log.Part, log.Base + slot * Bytes, (const uint8_t *) &item, Bytes) != Bytes ||
        fal_partition_read(log.Part, log.Base + slot * Bytes, (uint8_t *) &verify, Bytes) != Bytes ||
        memcmp(&item, &verify, Bytes))
        return false;
    const uint32_t key = SYS_Enter_Critical();
    Remember(log, slot, item);
    ++log.Next;
    SYS_Exit_Critical(key);
    return true;
}
} // namespace

bool Event_Enqueue(const Struct_Sys_Event &event)
{
    const uint32_t key = SYS_Enter_Critical();
    const bool active = Storage_Run_Active();
    // 普通文字调试保留最后八个槽给告警和健康故障。
    const unsigned limit = event.Kind == SYS_EVENT_INFO ? Depth - 8 : Depth;
    const bool ok =
        Head - Tail < limit && (!Mounted || (Enabled && Logs[active ? Storage_Run_Bank() : BootLog].Stats.Ready));
    if (ok)
    {
        Struct_Sys_Event &dst = Queue[Head++ % Depth];
        dst = event;
        dst.Session = active ? Storage_Run_Id() : 0;
    }
    else if (Dropped != UINT32_MAX)
        ++Dropped;
    SYS_Exit_Critical(key);
    return ok;
}

bool Sys_Event_Record(uint32_t code, uint32_t argument)
{
    Struct_Sys_Event event = {};
    event.Timestamp_us = SYS_Timestamp_Get_Microsecond();
    event.Kind = SYS_EVENT_USER;
    event.Code = code;
    event.Argument = argument;
    return Event_Enqueue(event);
}

// EV02 文本占用原设备描述区的 36 字节。按对象表示复制，保留其他种类的布局。
bool Class_Sys_Event::Text(uint8_t kind, const char *text, int32_t arg, bool has_arg)
{
    if (!text)
        return false;
    const size_t length = strnlen(text, 33);
    if (!length || length > 32)
        return false;
    for (size_t i = 0; i < length; ++i)
        if ((uint8_t) text[i] < 32 || text[i] == 127)
            return false;
    Struct_Sys_Event e = {};
    e.Timestamp_us = SYS_Timestamp_Get_Microsecond();
    e.Kind = kind;
    e.Type = length;
    e.Previous = has_arg;
    memcpy((uint8_t *) &e + TextOffset, text, length);
    memcpy((uint8_t *) &e + ArgumentOffset, &arg, 4);
    return Event_Enqueue(e);
}

bool Sys_Event_Read_Text(const Struct_Sys_Event &e, char (&text)[33], int32_t *arg)
{
    if (e.Kind < SYS_EVENT_INFO || e.Kind > SYS_EVENT_ERROR || !e.Type || e.Type > 32)
        return false;
    memcpy(text, (const uint8_t *) &e + TextOffset, e.Type);
    text[e.Type] = 0;
    if (arg)
        memcpy(arg, (const uint8_t *) &e + ArgumentOffset, 4);
    return true;
}

void Event_Disable_Locked()
{
    Enabled = false;
    Mounted = true;
    Head = Tail = 0;
    for (unsigned i = 0; i < sizeof(Logs) / sizeof(Logs[0]); ++i)
        Logs[i] = {};
}

void Event_Mount_Locked()
{
    if (Mounted)
        Head = Tail = Dropped = 0;
    const uint32_t run = Storage_Run_Id(), bank = Storage_Run_Bank();
    Enabled = Scan(Logs[BootLog], BootLog, 0) && Scan(Logs[bank], bank, run) &&
              Scan(Logs[bank ^ 1], bank ^ 1, run ? run - 1 : 0);
    Mounted = true;
}

void Event_Start_Run_Locked()
{
    const uint32_t bank = Storage_Run_Bank();
    Log &log = Logs[bank];
    // 新运行从第 0 扇区开始。其余旧扇区按 session 过滤，按需回收。
    if (Scan(log, bank, 0))
        log.Stats.Session = Storage_Run_Id();
}

Struct_Sys_Event_Stats Sys_Event_Get_Stats(Enum_Event_View view)
{
    const uint32_t key = SYS_Enter_Critical();
    Struct_Sys_Event_Stats stats = Select(view).Stats;
    stats.Ready &= Enabled;
    stats.Pending = Head - Tail;
    stats.Dropped = Dropped;
    SYS_Exit_Critical(key);
    return stats;
}

bool Sys_Event_Get_Last(Struct_Sys_Event *out, bool fault_only, Enum_Event_View view)
{
    if (!out)
        return false;
    const uint32_t key = SYS_Enter_Critical();
    const Log &log = Select(view);
    *out = fault_only ? log.Fault : log.Last;
    const bool ok = Enabled && out->Magic == Magic;
    SYS_Exit_Critical(key);
    return ok;
}

bool Event_Flush_Locked()
{
    if (!Enabled)
        return false;
    unsigned count = 0;
    for (; count < 4; ++count)
    {
        const uint32_t key = SYS_Enter_Critical();
        const bool empty = Head == Tail;
        SYS_Exit_Critical(key);
        if (empty)
            break;
        const Struct_Sys_Event &item = Queue[Tail % Depth];
        Log &log = Logs[item.Session ? Storage_Run_Bank() : BootLog];
        const bool ok = Write(log, item);
        const uint32_t mask = SYS_Enter_Critical();
        ++Tail;
        if (!ok)
        {
            log.Stats.Ready = false;
            ++Dropped;
        }
        SYS_Exit_Critical(mask);
        if (!ok)
            break;
    }
    return count != 0;
}

bool Event_Read_Page_Locked(Struct_Sys_Event_Page *page)
{
    if (!Enabled || !page || !page->Number)
        return false;
    const Log &log = Select(page->View);
    if (!log.Stats.Ready)
        return false;
    page->Count = 0;
    uint64_t skip = (page->Number - 1ULL) * 6U;
    uint32_t seq = log.Last.Sequence;
    for (unsigned i = 0; i < log.Size && seq && page->Count < 6; ++i, --seq)
    {
        const unsigned slot = (seq - 1) % log.Size;
        if (log.Seq[slot] != seq)
            continue;
        if (skip)
        {
            --skip;
            continue;
        }
        Struct_Sys_Event &e = page->Items[page->Count];
        if (fal_partition_read(log.Part, log.Base + slot * Bytes, (uint8_t *) &e, Bytes) != Bytes || !Valid(e) ||
            e.Sequence != seq || e.Session != log.Stats.Session)
            return false;
        ++page->Count;
    }
    return true;
}

bool Event_Clear_Locked()
{
    if (!Enabled || (!Storage_Run_Active() && Storage_Run_Id()))
        return false;
    const unsigned index = Storage_Run_Active() ? Storage_Run_Bank() : BootLog;
    Log &log = Logs[index];
    const uint32_t session = log.Stats.Session;
    const uint32_t key = SYS_Enter_Critical();
    log.Stats.Ready = false;
    const uint32_t previous = Head;
    SYS_Exit_Critical(key);
    const bool ok = fal_partition_erase(log.Part, log.Base, log.Size * Bytes) == (int) (log.Size * Bytes);
    Storage_Reset_IO();
    const bool valid = Scan(log, index, session);
    if (ok && valid)
        Tail = previous;
    return ok && valid;
}
