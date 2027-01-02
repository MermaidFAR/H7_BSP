/**
 * @file    sys_storage.cpp
 * @author  zzm
 * @brief   Flash 仲裁、异步请求与崩溃归档
 */

#include "sys_storage.h"
#include "cmsis_os2.h"
#include "storage_internal.h"
#include "sys_blackbox.h"
#include "bb02.h"
#include "sys_safety.h"
#include <string.h>

static constexpr uint32_t Slots = 16U;
static_assert(sizeof(Struct_Sys_Crash_Record) <= FAL_SECTOR_SIZE, "Crash exceeds sector");
static STORAGE_D1 Struct_Sys_Crash_Record Pending, Latest, Verify;
static const struct fal_partition *Crash;
static uint32_t Archive_Count, Latest_Slot;
static bool Ready, Busy;
static osThreadId_t Reader;
static osThreadId_t Requester;
static Enum_Sys_Storage_Request Request;
static Struct_Sys_Event_Page *Event_Page;
static bool Success;

enum Enum_Request_State
{
    EMPTY,
    SUBMITTING,
    QUEUED,
    COMPLETE
};
static uint32_t State;

bool Sys_Storage_Is_Ready(void)
{
    return __atomic_load_n(&Ready, __ATOMIC_ACQUIRE);
}

bool Storage_Try_Lock(void)
{
    if (!Sys_Storage_Is_Ready() || __atomic_test_and_set(&Busy, __ATOMIC_ACQUIRE))
    {
        return false;
    }
    Storage_Reset_IO();
    return true;
}

void Storage_Unlock(void)
{
    __atomic_clear(&Busy, __ATOMIC_RELEASE);
}

static bool Owns_Read(void)
{
    const osThreadId_t id = osThreadGetId();
    return id != nullptr && __atomic_load_n(&Reader, __ATOMIC_ACQUIRE) == id;
}

bool Sys_Storage_Acquire_External_Read(uint32_t timeout_ms)
{
    const osThreadId_t id = osThreadGetId();
    if (id == nullptr || Owns_Read() || !Sys_Storage_Is_Ready())
    {
        return false;
    }
    const uint32_t start = osKernelGetTickCount();
    const uint64_t ticks = ((uint64_t) timeout_ms * osKernelGetTickFreq() + 999U) / 1000U;
    while (!Storage_Try_Lock())
    {
        if (osKernelGetTickCount() - start >= ticks || osDelay(1U) != osOK)
        {
            return false;
        }
    }
    __atomic_store_n(&Reader, id, __ATOMIC_RELEASE);
    return true;
}

void Sys_Storage_Release_External_Read(void)
{
    if (Owns_Read())
    {
        __atomic_store_n(&Reader, nullptr, __ATOMIC_RELEASE);
        Storage_Unlock();
    }
}

bool Sys_Storage_Read_Partition_Bytes(const char *part_name, uint32_t offset, void *dst, uint32_t length)
{
    if (!Owns_Read() || part_name == nullptr || dst == nullptr)
    {
        return false;
    }
    const struct fal_partition *part = fal_partition_find(part_name);
    return part != nullptr && offset <= part->len && length <= part->len - offset &&
           fal_partition_read(part, offset, (uint8_t *) dst, length) == (int) length;
}

bool Sys_Storage_Read_Raw_Partition(const char *part_name, uint32_t offset, void *dst, uint32_t length)
{
    if (Owns_Read())
    {
        return Sys_Storage_Read_Partition_Bytes(part_name, offset, dst, length);
    }
    if (!Sys_Storage_Acquire_External_Read(0U))
    {
        return false;
    }
    const bool ok = Sys_Storage_Read_Partition_Bytes(part_name, offset, dst, length);
    Sys_Storage_Release_External_Read();
    return ok;
}

static uint32_t Record_CRC(const Struct_Sys_Crash_Record &record)
{
    return Sys_Fault_Compute_CRC32(&record, offsetof(Struct_Sys_Crash_Record, Crc32));
}

static bool Valid_Record(const Struct_Sys_Crash_Record &record)
{
    return record.Magic == SYS_FAULT_MAGIC && record.Version == SYS_FAULT_VERSION &&
           record.Text_Length < sizeof(record.Text) && record.Text[record.Text_Length] == '\0' &&
           record.Task_Name[sizeof(record.Task_Name) - 1U] == '\0' && record.Crc32 == Record_CRC(record);
}

static bool Scan(void)
{
    uint32_t count = 0U;
    Latest_Slot = Slots - 1U;
    for (uint32_t i = 0; i < Slots; i++)
    {
        if (fal_partition_read(Crash, i * FAL_SECTOR_SIZE, (uint8_t *) &Verify, sizeof(Verify)) != (int) sizeof(Verify))
        {
            return false;
        }
        if (Valid_Record(Verify))
        {
            if (count == 0U || (int32_t) (Verify.Sequence - Latest.Sequence) > 0)
            {
                Latest = Verify;
                Latest_Slot = i;
            }
            count++;
        }
    }
    __atomic_store_n(&Archive_Count, count, __ATOMIC_RELEASE);
    return true;
}

static bool Archive(void)
{
    if (!Sys_Fault_Read_Pending(&Pending))
    {
        return false;
    }
    // 回读已成功而清除 D3 前发生复位时，重用已写好的槽。
    if (Archive_Count != 0U && Pending.Sequence == Latest.Sequence &&
        memcmp(&Pending, &Latest, sizeof(Pending)) == 0)
    {
        Sys_Fault_Clear_Pending();
        return true;
    }
    // 冷启动 D3 可能丢失序号，归档仍保持模 2^32 递增。
    if (Archive_Count != 0U && (int32_t) (Pending.Sequence - Latest.Sequence) <= 0)
    {
        Pending.Sequence = Latest.Sequence + 1U;
        Pending.Crc32 = Record_CRC(Pending);
    }
    const uint32_t offset = ((Latest_Slot + 1U) % Slots) * FAL_SECTOR_SIZE;
    if (fal_partition_erase(Crash, offset, FAL_SECTOR_SIZE) != (int) FAL_SECTOR_SIZE ||
        fal_partition_write(Crash, offset, (const uint8_t *) &Pending, sizeof(Pending)) != (int) sizeof(Pending) ||
        fal_partition_read(Crash, offset, (uint8_t *) &Verify, sizeof(Verify)) != (int) sizeof(Verify) ||
        !Valid_Record(Verify) || memcmp(&Verify, &Pending, sizeof(Verify)) != 0)
    {
        return false;
    }
    Sys_Fault_Clear_Pending();
    return Scan();
}

uint32_t Sys_Storage_Get_Crash_Archive_Count(void)
{
    return __atomic_load_n(&Archive_Count, __ATOMIC_ACQUIRE);
}

bool Sys_Storage_Read_Latest_Crash(Struct_Sys_Crash_Record *out)
{
    const bool owned = Owns_Read();
    if (out == nullptr || (!owned && !Storage_Try_Lock()))
    {
        return false;
    }
    const bool found = Sys_Storage_Get_Crash_Archive_Count() != 0U;
    if (found)
    {
        *out = Latest;
    }
    if (!owned)
    {
        Storage_Unlock();
    }
    return found;
}

bool Sys_Storage_Init(void)
{
    Sys_Blackbox_Set_Enabled(false);
    __atomic_store_n(&Ready, false, __ATOMIC_RELEASE);
    Storage_Reset_IO();
    State = EMPTY;
    Archive_Count = 0U;
    if (!Storage_Flash_Ready() || fal_init() != 8)
    {
        return false;
    }
    Crash = fal_partition_find("crash_log");
    const bool pending = Sys_Fault_Has_Pending_Record();
    if (Crash == nullptr || !Scan() || (pending && !Archive()) ||
        !Param_Mount_Locked())
    {
        return false;
    }
    Storage_Reset_IO();
    const bool mounted = Recording_Mount_Locked();
    // 崩溃后的再次上电只读保留现场，等待用户显式开始，避免连续异常复位推进两次轮换。
    if (pending) Sys_Blackbox_Set_Mode(BLACKBOX_MANUAL);
    __atomic_store_n(&Ready, true, __ATOMIC_RELEASE);
    return mounted;
}

bool Sys_Storage_Request(Enum_Sys_Storage_Request request, Struct_Sys_Event_Page *page)
{
    uint32_t expected = EMPTY;
    const osThreadId_t id = osThreadGetId();
    if ((request == SYS_STORAGE_READ_EVENTS && page == nullptr) ||
        (request == SYS_STORAGE_PAUSE_FOR_MSC && Owns_Read()) ||
        request < SYS_STORAGE_SAVE_PARAMS || request > SYS_STORAGE_PAUSE_FOR_MSC ||
        id == nullptr || !Sys_Storage_Is_Ready() ||
        !__atomic_compare_exchange_n(&State, &expected, SUBMITTING, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED))
    {
        return false;
    }
    Requester = id;
    Request = request;
    Event_Page = page;
    __atomic_store_n(&State, QUEUED, __ATOMIC_RELEASE);
    return true;
}

bool Sys_Storage_Poll(bool *success)
{
    if (success == nullptr || __atomic_load_n(&State, __ATOMIC_ACQUIRE) != COMPLETE || Requester != osThreadGetId())
    {
        return false;
    }
    *success = Success;
    __atomic_store_n(&State, EMPTY, __ATOMIC_RELEASE);
    return true;
}

bool Sys_Storage_Service(void)
{
    if (!Storage_Try_Lock())
    {
        return false;
    }
    if (__atomic_load_n(&State, __ATOMIC_ACQUIRE) != QUEUED)
    {
        if (Sys_Safety_Is_Exporting())
        {
            Storage_Unlock();
            return false;
        }
        const bool started = Recording_Service_Locked();
        Storage_Reset_IO();
        const bool events = Event_Flush_Locked();
        Storage_Reset_IO();
        const bool flushed = Blackbox_Flush_Locked();
        Storage_Reset_IO();
        const bool snapshot = Storage_Run_Active() && Snapshot_Service_Locked();
        Storage_Unlock();
        return started || events || flushed || snapshot;
    }
    switch (Request)
    {
    case SYS_STORAGE_SAVE_PARAMS:
        Success = Param_Save_Locked(nullptr);
        break;
    case SYS_STORAGE_RESET_PARAMS:
        Success = Param_Reset_Locked();
        break;
    case SYS_STORAGE_CLEAR_BLACKBOX:
        Success = Blackbox_Clear_Locked();
        break;
    case SYS_STORAGE_RELEASE_BLACKBOX:
        Success = Blackbox_Release_Locked();
        break;
    case SYS_STORAGE_READ_EVENTS:
        Success = Event_Read_Page_Locked(Event_Page);
        break;
    case SYS_STORAGE_CLEAR_EVENTS:
        Success = Event_Clear_Locked();
        break;
    case SYS_STORAGE_CLEAR_CRASH:
        Success = fal_partition_erase_all(Crash) == (int) Crash->len;
        Storage_Reset_IO();
        Success = Scan() && Success;
        break;
    case SYS_STORAGE_PAUSE_FOR_MSC:
        __atomic_store_n(&Reader, Requester, __ATOMIC_RELEASE);
        Success = true;
        break;
    }
    if (Request != SYS_STORAGE_PAUSE_FOR_MSC)
    {
        Storage_Unlock();
    }
    __atomic_store_n(&State, COMPLETE, __ATOMIC_RELEASE);
    return true;
}
