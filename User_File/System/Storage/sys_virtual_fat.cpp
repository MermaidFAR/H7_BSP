/**
 * @file    sys_virtual_fat.cpp
 * @author  zzm
 * @brief   只读 FAT16 虚拟卷，导出文本、A/B 波形、事件、运行目录和快照
 */

#include "sys_virtual_fat.h"
#include "fal_cfg.h"
#include "sys_storage.h"
#include "sys_health.h"
#include "sys_recording.h"
#include "sys_param.h"
#include <stdio.h>
#include <string.h>
#include "cmsis_os2.h"
#include "stm32h7xx.h"
#include "sys_safety.h"
extern "C" osThreadId_t StorageTaskHandle;

static constexpr uint32_t Block = 512, Per_Cluster = 8, Cluster = Block * Per_Cluster;
// 8 MiB / 4 KiB 仅 2048 簇，会被判为 FAT12。额外空簇按需返回零，不占用 Flash。
static constexpr uint32_t Clusters = 4120;
static constexpr uint32_t FAT_Blocks = ((Clusters + 2) * 2 + Block - 1) / Block;
static constexpr uint32_t Root = 1 + FAT_Blocks * 2, Data = Root + 1;
static constexpr uint32_t Blocks = Data + Clusters * Per_Cluster;
static_assert(Clusters >= 4085 && Blocks <= 65535, "FAT16 geometry");
static const char Label[] = "CAT_BSP    ";
struct File
{
    const char *Name, *Partition;
    uint32_t First, Size;
};
static File Files[10];
static unsigned Count;
static uint32_t End_Cluster;
static void Add(const char *name, const char *part, uint32_t bytes)
{
    Files[Count++] = {name,part,End_Cluster,bytes};
    End_Cluster += (bytes+Cluster-1)/Cluster;
}
#define FAT_D1 __attribute__((section(".ram_d1_data"), aligned(32)))
static FAT_D1 char Text[4][Cluster];
static FAT_D1 union
{
    Struct_Sys_Health Health;
    Struct_Sys_Crash_Record Crash;
} Snapshot;

static bool Ready, Boot;
static uint32_t Volume_Id = 0x43415400U;

static size_t Format_Health(char *buf)
{
    Struct_Sys_Health &h = Snapshot.Health;
    if (!Sys_Health_GetSnapshot(&h))
    {
        return 0;
    }
    const float voltage = h.Power_Voltage_V;
    const unsigned mv = voltage >= 0.0f && voltage < 1000.0f ? (unsigned) (voltage * 1000.0f + 0.5f) : 0;
    int used = snprintf(buf, Cluster,
        "Health ABI v%u state=%u safe=%u\nVoltage=%u.%03u V\n"
        "IMU state=%u reason=0x%08lx\nFlash state=%u reason=0x%08lx\n"
        "Devices online=%u offline=%u\nWCET (us) Last Avg Max Overrun\n",
        (unsigned) h.ABI_Version, (unsigned) h.Overall_State, (unsigned) h.Safe_To_Run, mv / 1000, mv % 1000,
        (unsigned) h.IMU.State, (unsigned long) h.IMU.Reason, (unsigned) h.Flash.State,
        (unsigned long) h.Flash.Reason, (unsigned) h.Online_Device_Count, (unsigned) h.Offline_Device_Count);
    for (unsigned i = 0; i < SYS_PROFILE_MAX_SLOTS; ++i)
    {
        if (used < 0 || (unsigned) used >= Cluster)
        {
            return 0;
        }
        const Struct_Sys_Profile_Stat &slot = h.Profile[i];
        const int n = snprintf(buf + used, Cluster - used, "%s %lu %lu %lu %lu\n",
            Sys_Profile_Slot_Name((Enum_Sys_Profile_Slot) i), (unsigned long) slot.Last_us,
            (unsigned long) slot.Avg_us, (unsigned long) slot.Max_us, (unsigned long) slot.Overrun_Count);
        if (n < 0)
        {
            return 0;
        }
        used += n;
    }
    return (unsigned) used < Cluster ? (size_t) used : 0;
}

static size_t Format_Crash(char *buf)
{
    Struct_Sys_Crash_Record &c = Snapshot.Crash;
    if (!Sys_Storage_Read_Latest_Crash(&c))
    {
        return (size_t) snprintf(buf, Cluster, "No crash recorded.\n");
    }
    const int n = snprintf(buf, Cluster,
        "Crash #%lu type=%lu task=%.32s\nLR=%08lx SP=%08lx CFSR=%08lx HFSR=%08lx BFAR=%08lx MMFAR=%08lx\n",
        (unsigned long) c.Sequence, (unsigned long) c.Fault_Type, c.Task_Name,
        (unsigned long) c.Fault_LR, (unsigned long) c.Fault_SP, (unsigned long) c.CFSR,
        (unsigned long) c.HFSR, (unsigned long) c.BFAR, (unsigned long) c.MMFAR);
    if (n < 0 || c.Text_Length > sizeof(c.Text) || (unsigned) n + c.Text_Length > Cluster)
    {
        return 0;
    }
    memcpy(buf + n, c.Text, c.Text_Length);
    return (size_t) n + c.Text_Length;
}

bool Sys_Virtual_FAT_Is_Ready(void)
{
    return __atomic_load_n(&Ready, __ATOMIC_ACQUIRE);
}

void Sys_Virtual_FAT_Boot_Export(void)
{
    Boot = true;
    Sys_Safety_Latch_Boot_Export();
}

bool Sys_Virtual_FAT_Stop_Required(void)
{
    return Sys_Safety_Is_Exporting();
}

static bool Mount(bool enable)
{
    if (!enable)
    {
        if (__atomic_exchange_n(&Ready, false, __ATOMIC_ACQ_REL))
        {
            Sys_Storage_Release_External_Read();
        }
        Sys_Safety_Set_Export(false);
        return true;
    }
    if (Sys_Virtual_FAT_Is_Ready())
    {
        return true;
    }
    // 按键在调度前锁存停机。普通运行中不能仅凭主机命令进入导出模式。
    if (Sys_Safety_Is_Safe() || !Sys_Storage_Acquire_External_Read(0))
    {
        return false;
    }
    End_Cluster=2;
    Count=0;
    Add("HEALTH  TXT",nullptr,Format_Health(Text[0]));
    Add("PARAMS  TXT",nullptr,Sys_Param_Format_All(Text[1],Cluster));
    Add("CRASH   TXT",nullptr,Format_Crash(Text[2]));
    const Struct_Recording_Status r = Sys_Recording_Status();
    const int n=snprintf(Text[3],Cluster,
        "active=%u latest=%lu bank=%s older=%lu error=%u snapshot_busy=%u\r\n",
        r.Active,(unsigned long)r.Run_Id,!r.Run_Id ? "-" : r.Bank ? "B":"A",
        (unsigned long)r.Previous_Id,r.Error,r.Snapshot_Busy);
    Add("RUNS    TXT",nullptr,n>0 ? (unsigned)n : 0U);
    Add("WAVE_A  BIN","wave_a",FAL_WAVE_BYTES);
    Add("WAVE_B  BIN","wave_b",FAL_WAVE_BYTES);
    Add("RUN_METABIN","run_meta",FAL_META_BYTES);
    Add("EVENTS  BIN","event_log",FAL_EVENT_BYTES);
    Add("STARTUP BIN","startup_log",FAL_STARTUP_BYTES);
    Add("SNAPSHOTBIN","snapshot",FAL_SNAPSHOT_BYTES);
    if (!Files[0].Size || Files[1].Size >= Cluster || !Files[2].Size || !Files[3].Size ||
        Files[3].Size>=Cluster || End_Cluster>Clusters+2)
    {
        Sys_Storage_Release_External_Read();
        return false;
    }
    Sys_Safety_Set_Export(true);
    ++Volume_Id;
    __atomic_store_n(&Ready, true, __ATOMIC_RELEASE);
    return true;
}

// 请求与响应共用一个原子邮箱。整个导出会话只由 StorageTask 持锁、读盘及释放。
enum Enum_FAT_Request { FAT_IDLE, FAT_ON, FAT_OFF, FAT_OK, FAT_FAILED };
static uint32_t Request;

bool Sys_Virtual_FAT_Set_Export_Mode(bool enable)
{
    if (__get_IPSR() || !Sys_Storage_Is_Ready() || osThreadGetId() == nullptr)
    {
        return false;
    }
    if (osThreadGetId() != StorageTaskHandle)
    {
        uint32_t expected = FAT_IDLE;
        if (!__atomic_compare_exchange_n(&Request, &expected, enable ? FAT_ON : FAT_OFF, false,
                                         __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
        {
            return false;
        }
        uint32_t result;
        while ((result = __atomic_load_n(&Request, __ATOMIC_ACQUIRE)) <= FAT_OFF)
        {
            osDelay(1U);
        }
        __atomic_store_n(&Request, FAT_IDLE, __ATOMIC_RELEASE);
        return result == FAT_OK;
    }
    return Mount(enable);
}

void Sys_Virtual_FAT_Service(void)
{
    if (__get_IPSR() || osThreadGetId() != StorageTaskHandle)
    {
        return;
    }
    if (Boot && Mount(true))
    {
        Boot = false;
    }
    const uint32_t request = __atomic_load_n(&Request, __ATOMIC_ACQUIRE);
    if (request == FAT_ON || request == FAT_OFF)
    {
        Boot = false;
        const bool ok = Mount(request == FAT_ON);
        __atomic_store_n(&Request, ok ? FAT_OK : FAT_FAILED, __ATOMIC_RELEASE);
    }
}

void Sys_Virtual_FAT_Get_Capacity(uint32_t *count, uint16_t *size)
{
    if (count != nullptr)
    {
        *count = Blocks;
    }
    if (size != nullptr)
    {
        *size = Block;
    }
}

static void Put16(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t) value;
    p[1] = (uint8_t) (value >> 8);
}

static void Put32(uint8_t *p, uint32_t value)
{
    Put16(p, value);
    Put16(p + 2, value >> 16);
}

static void Boot_Sector(uint8_t *p)
{
    memcpy(p, "\xeb\x3c\x90MSDOS5.0", 11);
    Put16(p + 11, Block);
    p[13] = Per_Cluster;
    Put16(p + 14, 1);
    p[16] = 2;
    Put16(p + 17, 16);
    Put16(p + 19, Blocks);
    p[21] = 0xf8;
    Put16(p + 22, FAT_Blocks);
    Put16(p + 24, 32);
    Put16(p + 26, 64);
    p[36] = 0x80;
    p[38] = 0x29;
    Put32(p + 39, Volume_Id);
    memcpy(p + 43, Label, 11);
    memcpy(p + 54, "FAT16   ", 8);
    Put16(p + 510, 0xaa55);
}

static void Directory(uint8_t *p)
{
    memcpy(p, Label, 11);
    p[11] = 8;
    for (unsigned i = 0; i < Count; ++i)
    {
        p += 32;
        memcpy(p, Files[i].Name, 11);
        p[11] = 1;
        Put16(p + 24, 0x21); // 1980-01-01
        Put16(p + 26, Files[i].Size ? Files[i].First : 0);
        Put32(p + 28, Files[i].Size);
    }
}

static void FAT_Sector(uint8_t *p, uint32_t sector)
{
    for (unsigned i = 0; i < Block / 2; ++i)
    {
        const unsigned c = sector * (Block / 2) + i;
        if (c >= End_Cluster) break;
        uint32_t next = c == 0 ? 0xfff8 : 0xffff;
        for (unsigned j=0; j<Count; ++j)
        {
            const File &file = Files[j];
            if (c >= file.First && c+1 < file.First+(file.Size+Cluster-1)/Cluster)
            {
                next=c+1;
                break;
            }
        }
        Put16(p + i * 2, next);
    }
}

static bool Read_One(uint32_t lba, uint8_t *buf)
{
    memset(buf, 0, Block);
    if (lba == 0)
    {
        Boot_Sector(buf);
    }
    else if (lba < Root)
    {
        FAT_Sector(buf, (lba - 1) % FAT_Blocks);
    }
    else if (lba == Root)
    {
        Directory(buf);
    }
    else
    {
        for (unsigned i=0; i<Count; ++i)
        {
            const File &file = Files[i];
            const uint32_t start=Data+(file.First-2)*Per_Cluster;
            if (lba < start) break;
            const uint32_t offset=(lba-start)*Block;
            if (offset >= file.Size) continue;
            const uint32_t n=file.Size-offset < Block ? file.Size-offset : Block;
            if (file.Partition)
                return Sys_Storage_Read_Partition_Bytes(file.Partition,offset,buf,n);
            memcpy(buf,Text[i]+offset,n);
            break;
        }
    }
    return true;
}

bool Sys_Virtual_FAT_Read_Sector(uint32_t lba, uint8_t *buf, uint32_t count)
{
    if (__get_IPSR() || osThreadGetId() != StorageTaskHandle)
    {
        return false;
    }
    if (!Sys_Virtual_FAT_Is_Ready() || buf == nullptr || !count || lba >= Blocks || count > Blocks - lba)
    {
        return false;
    }
    for (uint32_t i = 0; i < count; ++i)
    {
        if (!Read_One(lba + i, buf + i * Block))
        {
            return false;
        }
    }
    return true;
}

bool Sys_Virtual_FAT_Write_Sector(uint32_t, const uint8_t *, uint32_t)
{
    return false;
}
