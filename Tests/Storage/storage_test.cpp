/** @file storage_test.cpp @author zzm @brief NOR 故障注入与真实 FlashDB/FAL 集成回归。 */
#include "bsp_w25q64jv.h"
#include "storage_internal.h"
#include "sys_blackbox.h"
#include "sys_param.h"
#include "sys_profile.h"
#include "sys_safety.h"
#include "sys_storage.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#define CHECK(test)                                                    \
    do                                                                 \
    {                                                                  \
        if (!(test))                                                   \
        {                                                              \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #test); \
            abort();                                                   \
        }                                                              \
    } while (0)

static uint8_t NOR[8388608];
static constexpr uint32_t TS_Start = 0x030000U;
static constexpr uint32_t TS_End = 0x7f0000U;
static uint32_t Cut = UINT32_MAX;
static uint32_t Erases, Writes, Reads;
static bool Delay, Fail_Read, Fail_Erase;
uint64_t Now;
Class_NOR BSP_W25Q64JV;
extern Struct_Sys_Crash_Record Fault_Record;

bool Sys_Safety_Is_Exporting() { return false; }

static void Push(uint32_t number)
{
    Struct_Sys_Blackbox_Frame frame = {};
    frame.Timestamp_us = (uint64_t) number * 2000U;
    frame.Channel_Mask = 1U;
    frame.Values[0] = (float) number;
    CHECK(Sys_Blackbox_Push(&frame));
}

bool Class_NOR::Read_Data(void *dst, uint32_t address, uint32_t size)
{
    CHECK(Online && address < sizeof(NOR) && size <= sizeof(NOR) - address);
    Reads++;
    if (Fail_Read)
    {
        return false;
    }
    memcpy(dst, NOR + address, size);
    return true;
}

bool Class_NOR::Write_Data(const void *src, uint32_t address, uint32_t size)
{
    CHECK(Online && address < sizeof(NOR) && size <= sizeof(NOR) - address);
    Writes++;
    const uint8_t *bytes = (const uint8_t *) src;
    for (uint32_t i = 0; i < size; i++)
    {
        if (Cut == 0U)
        {
            return false;
        }
        if (Cut != UINT32_MAX)
        {
            Cut--;
        }
        if ((NOR[address + i] & bytes[i]) != bytes[i])
        {
            return false;
        }
        NOR[address + i] &= bytes[i];
    }
    return true;
}

bool Class_NOR::Erase_Sector(uint32_t address)
{
    CHECK(Online && address % 4096 == 0 && address < sizeof(NOR));
    Erases++;
    if (Fail_Erase)
    {
        return false;
    }
    if (Delay && address >= TS_Start)
    {
        Delay = false;
        // 擦除阻塞消费者期间，每 2 ms 触发一次控制任务。
        const uint32_t before = Reads + Writes + Erases;
        Struct_Sys_Blackbox_Stats stats;
        Sys_Blackbox_Get_Stats(&stats);
        for (uint32_t i = 1; i <= 200; i++)
        {
            Now += 2000U;
            Push(stats.Pushed_Count + i);
        }
        CHECK(before == Reads + Writes + Erases);
    }
    memset(NOR + address, 0xff, 4096);
    return true;
}

static void Boot()
{
    Sys_Fault_Init();
    CHECK(Sys_Storage_Init());
    CHECK(Sys_Storage_Is_Ready());
}

static void Request(Enum_Sys_Storage_Request op, bool expected = true)
{
    bool result;
    CHECK(Sys_Storage_Request(op));
    CHECK(!Sys_Storage_Request(op));
    CHECK(!Sys_Storage_Poll(&result));
    CHECK(Sys_Storage_Service());
    CHECK(Sys_Storage_Poll(&result) && result == expected);
    CHECK(!Sys_Storage_Poll(&result));
}

static void Params()
{
    float gain = 0.0f;
    const float initial = 1.25f;
    int32_t bias = -2;
    uint32_t rate = 500;
    uint8_t calibration[] = {1, 2, 3};
    Struct_Sys_Param_Desc params[] = {
        {"gain", SYS_PARAM_TYPE_FLOAT, &gain, 4, 0.0f, 10.0f, &initial},
        {"bias", SYS_PARAM_TYPE_INT32, &bias, 4, -100.0f, 100.0f, nullptr},
        {"rate", SYS_PARAM_TYPE_UINT32, &rate, 4, 0.0f, 4294967296.0f, nullptr},
        {"imu", SYS_PARAM_TYPE_BLOB, calibration, 3, 0.0f, 0.0f, nullptr}};
    CHECK(Sys_Param_Register(params, 4));
    CHECK(!Sys_Param_Register(params, 1));
    params[0].Key = "01234567890123456789012345678901";
    CHECK(!Sys_Param_Register(params, 1));
    CHECK(Sys_Param_Get_Count() == 4 && Sys_Param_Get_Desc(4) == nullptr);
    CHECK(Sys_Param_Get_Desc(0)->Value_Ptr == &gain);
    Boot();
    CHECK(gain == initial);
    CHECK(!Sys_Param_Set_By_Name("gain", NAN) && !Sys_Param_Set_By_Name("gain", INFINITY));
    CHECK(!Sys_Param_Set_By_Name("gain", 11.0f) && !Sys_Param_Set_By_Name("bias", 1.5f));
    CHECK(!Sys_Param_Set_By_Name("rate", -1.0f) && !Sys_Param_Set_By_Name("rate", 4294967296.0f));
    CHECK(!Sys_Param_Set_By_Name("imu", 1.0f) && !Sys_Param_Set_By_Name("missing", 0.0f));
    CHECK(Sys_Param_Set_By_Name("gain", 0.125f));
    CHECK(Sys_Param_Set_By_Name("bias", -10.0f) && Sys_Param_Set_By_Name("rate", 1000.0f));
    calibration[0] = 55;
    Request(SYS_STORAGE_SAVE_PARAMS);
    gain = 0.0f;
    bias = 0;
    rate = 0;
    calibration[0] = 0;
    Boot();
    float out;
    CHECK(Sys_Param_Get_By_Name("rate", &out) && out == 1000.0f);
    CHECK(gain == 0.125f && bias == -10 && calibration[0] == 55);
    char text[128];
    CHECK(Sys_Param_Format_All(text, sizeof(text)) == strlen("gain=0.125\r\nbias=-10\r\nrate=1000\r\nimu=<blob 3 bytes>\r\n"));
    CHECK(strstr(text, "bias=-10\r\nrate=1000") != nullptr);
    CHECK(Sys_Param_Format_All(text, 4) == 0 && text[0] == 0);
    gain = NAN;
    CHECK(!Sys_Param_Save_Key("gain"));
    gain = 2.5f;
    CHECK(Sys_Param_Save_Key("gain"));
    gain = 0.0f;
    CHECK(Sys_Param_Load_All() && gain == 2.5f);
    // 写入 CRC 正确但数值或长度错误的 KV。
    struct fdb_kvdb db = {};
    struct fdb_blob blob;
    CHECK(fdb_kvdb_init(&db, "inject", "kv_param", nullptr, nullptr) == FDB_NO_ERR);
    const float bad = NAN;
    const int32_t high = 999;
    CHECK(fdb_kv_set_blob(&db, "gain", fdb_blob_make(&blob, &bad, 4)) == FDB_NO_ERR);
    CHECK(fdb_kv_set_blob(&db, "bias", fdb_blob_make(&blob, &high, 4)) == FDB_NO_ERR);
    CHECK(fdb_kv_set_blob(&db, "imu", fdb_blob_make(&blob, &high, 4)) == FDB_NO_ERR);
    Boot();
    CHECK(gain == initial && bias == -2 && calibration[0] == 1);
    Request(SYS_STORAGE_RESET_PARAMS);
    Boot();
    CHECK(rate == 500 && gain == initial);
    CHECK(Sys_Param_Save_All() && Sys_Param_Reset_Defaults());
}

static uint32_t First, Last, Total, Anchors;
static fdb_time_t Time;
static fdb_time_t Clock()
{
    return 1;
}
static bool Read_Batch(fdb_tsl_t tsl, void *arg)
{
    if (tsl->status != FDB_TSL_WRITE)
    {
        return false;
    }
    Struct_Sys_Blackbox_Frame data[30] = {};
    struct fdb_blob blob;
    CHECK(tsl->time > Time && tsl->log_len % 64 == 0 && tsl->log_len <= sizeof(data));
    Time = tsl->time;
    fdb_tsl_to_blob(tsl, fdb_blob_make(&blob, data, sizeof(data)));
    CHECK(fdb_blob_read((fdb_db_t) arg, &blob) == tsl->log_len);
    for (uint32_t i = 0; i < tsl->log_len / 64; i++)
    {
        CHECK(data[i].Magic == SYS_BLACKBOX_MAGIC);
        if (Total == 0)
        {
            First = data[i].Seq;
        }
        else
        {
            CHECK(data[i].Seq == Last + 1);
        }
        Last = data[i].Seq;
        Total++;
        if ((data[i].Flags & SYS_BLACKBOX_CRASH_ANCHOR) != 0)
        {
            Anchors++;
        }
        else
        {
            CHECK(data[i].Values[0] == (float) Last && data[i].Timestamp_us == (uint64_t) Last * 2000U);
        }
    }
    return false;
}

static void Read_Back()
{
    CHECK(Sys_Storage_Acquire_External_Read(0));
    struct fdb_tsdb db = {};
    db.parent.not_formatable = true;
    CHECK(fdb_tsdb_init(&db, "verify", "blackbox_tsdb", Clock, 1920, nullptr) == FDB_NO_ERR);
    First = Last = Total = Anchors = 0;
    Time = 0;
    fdb_tsl_iter(&db, Read_Batch, &db.parent);
    CHECK(fdb_tsdb_deinit(&db) == FDB_NO_ERR);
    Sys_Storage_Release_External_Read();
}

static void Drain()
{
    while (Sys_Storage_Service())
    {
    }
}

static void Ring()
{
    Boot();
    Struct_Sys_Blackbox_Frame frame = {};
    Sys_Blackbox_Set_Enabled(false);
    CHECK(!Sys_Blackbox_Push(&frame));
    Sys_Blackbox_Set_Enabled(true);
    for (uint32_t i = 1; i <= 512; i++)
    {
        Push(i);
    }
    CHECK(!Sys_Blackbox_Push(&frame));
    Sys_Blackbox_Set_Frozen(true);
    CHECK(!Sys_Blackbox_Push(&frame) && !Sys_Storage_Service());
    Sys_Blackbox_Set_Frozen(false);
    Drain();
    for (uint32_t i = 513; i <= 1024; i++)
    {
        Push(i);
    }
    Drain();
    Struct_Sys_Blackbox_Stats stats;
    Sys_Blackbox_Get_Stats(&stats);
    CHECK(stats.Dropped_Count == 1 && stats.Ring_High_Water == 512 && stats.Pushed_Count == 1024);
    CHECK(stats.Flushed_Count == 1024 && stats.TSDB_Used_Bytes > 65536);
    Read_Back();
    CHECK(Total == 1024 && Last == 1024);
    Boot();
    Push(1025);
    Drain();
    Read_Back();
    CHECK(Last == 1025);
    Request(SYS_STORAGE_CLEAR_BLACKBOX);
    Read_Back();
    CHECK(Total == 0);
    Sys_Blackbox_Get_Stats(&stats);
    CHECK(stats.TSDB_Used_Bytes == 0);
}

static void Rollover()
{
    Boot();
    Delay = true;
    for (uint32_t i = 0; i < 250 && Delay; i++)
    {
        for (uint32_t j = 1; j <= 512; j++)
        {
            Push(i * 512 + j);
        }
        Drain();
    }
    CHECK(!Delay && Now == 400000);
    Struct_Sys_Blackbox_Stats stats;
    Sys_Blackbox_Get_Stats(&stats);
    CHECK(stats.Dropped_Count == 0 && stats.Flushed_Count == stats.Pushed_Count);
    CHECK(stats.TSDB_Used_Bytes <= TS_End - TS_Start && stats.TSDB_Used_Bytes > TS_End - TS_Start - 4096);
    Struct_Sys_Profile_Stat profile;
    CHECK(Sys_Profile_Get_Stat(SYS_PROFILE_SLOT_STORAGE_FLUSH, &profile) && profile.Max_us == 400000);
    Read_Back();
    CHECK(First > 1 && Last == stats.Pushed_Count && Total == Last - First + 1);
    printf("rollover %u..%u, %u frames, 200 during erase, %u drops\n", First, Last, Total, stats.Dropped_Count);
}

static void Fault(uint32_t lr)
{
    Now += 100;
    Sys_Fault_Handle_Exception(lr, 0x20000000, 3);
    Sys_Fault_Init();
    CHECK(Sys_Fault_Has_Pending_Record());
}

static void Crash()
{
    Boot();
    Push(1);
    Drain();
    for (uint32_t i = 1; i <= 19; i++)
    {
        Fault(i);
        Boot();
        CHECK(!Sys_Fault_Has_Pending_Record() && Sys_Blackbox_Is_Frozen());
        CHECK(Sys_Storage_Get_Crash_Archive_Count() == (i < 16 ? i : 16));
    }
    Boot();
    CHECK(Sys_Blackbox_Is_Frozen());
    Read_Back();
    CHECK(Anchors == 19 && Total == 20);
    Struct_Sys_Crash_Record record;
    CHECK(Sys_Storage_Read_Latest_Crash(&record) && record.Sequence == 19 && record.Fault_LR == 19);
    CHECK(record.Crc32 == Sys_Fault_Compute_CRC32(&record, offsetof(Struct_Sys_Crash_Record, Crc32)));
    NOR[0x20000 + 2 * 4096 + 200] ^= 1;
    Boot();
    CHECK(Sys_Storage_Get_Crash_Archive_Count() == 15);
    CHECK(Sys_Storage_Read_Latest_Crash(&record) && record.Sequence == 18);
    memset(&Fault_Record, 0, sizeof(Fault_Record));
    Sys_Fault_Init();
    Fault(99);
    Boot();
    CHECK(Sys_Storage_Read_Latest_Crash(&record) && record.Sequence == 19 && record.Fault_LR == 99);
    Request(SYS_STORAGE_CLEAR_CRASH);
    Boot();
    CHECK(Sys_Storage_Get_Crash_Archive_Count() == 0 && !Sys_Storage_Read_Latest_Crash(&record));
}

static void Other_Reader()
{
    uint8_t byte;
    CHECK(!Sys_Storage_Acquire_External_Read(3));
    CHECK(!Sys_Storage_Read_Partition_Bytes("kv_param", 0, &byte, 1));
    Sys_Storage_Release_External_Read();
}

static void MSC()
{
    Boot();
    const struct fal_flash_dev *dev = fal_flash_device_find("w25q64jv");
    CHECK(dev && dev->len == sizeof(NOR) && dev->blk_size == 4096 && dev->write_gran == 1);
    CHECK(dev->ops.erase(1, 4096) < 0 && dev->ops.erase(0, 1) < 0);
    CHECK(fal_partition_find("kv_param")->len == 131072);
    CHECK(fal_partition_find("crash_log")->offset == 0x20000);
    CHECK(fal_partition_find("blackbox_tsdb")->len == TS_End - TS_Start);
    uint8_t bytes[64];
    CHECK(!Sys_Storage_Read_Partition_Bytes("kv_param", 0, bytes, 1));
    CHECK(Sys_Storage_Acquire_External_Read(0));
    CHECK(!Sys_Storage_Acquire_External_Read(0));
    std::thread other(Other_Reader);
    other.join();
    CHECK(Now == 3000);
    CHECK(Sys_Storage_Read_Partition_Bytes("blackbox_tsdb", 0, bytes, sizeof(bytes)));
    CHECK(memcmp(bytes, NOR + TS_Start, sizeof(bytes)) == 0);
    CHECK(!Sys_Storage_Read_Raw_Partition("crash_log", 65535, bytes, 2));
    CHECK(!Sys_Storage_Read_Raw_Partition("crash_log", UINT32_MAX, bytes, 2));
    CHECK(!Sys_Storage_Read_Raw_Partition("unknown", 0, bytes, 1));
    Push(1);
    CHECK(!Sys_Storage_Service() && !Sys_Param_Save_All() && !Sys_Blackbox_Clear());
    Sys_Storage_Release_External_Read();
    Request(SYS_STORAGE_PAUSE_FOR_MSC);
    CHECK(!Sys_Storage_Service());
    CHECK(Sys_Storage_Read_Partition_Bytes("crash_log", 0, bytes, 1) && bytes[0] == 255);
    Sys_Storage_Release_External_Read();
    CHECK(Sys_Storage_Service());
    CHECK(Sys_Storage_Read_Raw_Partition("blackbox_tsdb", 4096 - 64, bytes, 64));
    uint32_t magic;
    memcpy(&magic, bytes, sizeof(magic));
    CHECK(magic == SYS_BLACKBOX_MAGIC);
}

static void Failure()
{
    BSP_W25Q64JV.Online = false;
    CHECK(!Sys_Storage_Init() && !Sys_Storage_Service() && !Sys_Storage_Request(SYS_STORAGE_SAVE_PARAMS));
    BSP_W25Q64JV.Online = true;
    Boot();
    Fault(10);
    Boot();
    Fault(11);
    Cut = 103;
    CHECK(!Sys_Storage_Init() && Sys_Fault_Has_Pending_Record());
    Cut = UINT32_MAX;
    Boot();
    Struct_Sys_Crash_Record record;
    CHECK(Sys_Storage_Get_Crash_Archive_Count() == 2 && Sys_Storage_Read_Latest_Crash(&record));
    CHECK(record.Fault_LR == 11 && !Sys_Fault_Has_Pending_Record());
    Fail_Read = true;
    CHECK(!Sys_Storage_Init());
    Fail_Read = false;
    Boot();
    Fail_Erase = true;
    Request(SYS_STORAGE_CLEAR_CRASH, false);
    Fail_Erase = false;
    CHECK(Sys_Storage_Get_Crash_Archive_Count() == 2);
    NOR[TS_Start + 1] ^= 1;
    const uint32_t before = Erases;
    CHECK(!Sys_Storage_Init() && Erases == before);
    CHECK(Sys_Blackbox_Is_Frozen() && Sys_Storage_Is_Ready());
    uint8_t header[5];
    CHECK(Sys_Storage_Read_Raw_Partition("blackbox_tsdb", 0, header, sizeof(header)));
    CHECK(memcmp(header, NOR + TS_Start, sizeof(header)) == 0);
    CHECK(Sys_Storage_Read_Latest_Crash(&record) && record.Fault_LR == 11);
    Request(SYS_STORAGE_CLEAR_BLACKBOX);
    CHECK(!Sys_Blackbox_Is_Frozen());
    Push(1);
    Drain();
    Read_Back();
    CHECK(Total == 1);
    Cut = 48;
    Push(2);
    CHECK(!Sys_Storage_Service() && Sys_Blackbox_Is_Frozen());
    Cut = UINT32_MAX;
    Boot();
    Read_Back();
    CHECK(Total == 1 && Last == 1);
    Push(2);
    Drain();
    Read_Back();
    CHECK(Total == 2 && Last == 2);
}

static std::atomic<bool> Done;
static void Produce()
{
    for (uint32_t i = 1; i <= 50000; i++)
    {
        Struct_Sys_Blackbox_Frame frame = {};
        frame.Timestamp_us = (uint64_t) i * 2000U;
        frame.Values[0] = (float) i;
        while (!Sys_Blackbox_Push(&frame))
        {
            std::this_thread::yield();
        }
    }
    Done = true;
}

static void Concurrent()
{
    Boot();
    std::thread producer(Produce);
    while (!Done)
    {
        Sys_Storage_Service();
    }
    producer.join();
    Drain();
    Read_Back();
    CHECK(Total == 50000);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    memset(NOR, 0xff, sizeof(NOR));
    if (!strcmp(argv[1], "params"))
        Params();
    else if (!strcmp(argv[1], "ring"))
        Ring();
    else if (!strcmp(argv[1], "rollover"))
        Rollover();
    else if (!strcmp(argv[1], "crash"))
        Crash();
    else if (!strcmp(argv[1], "msc"))
        MSC();
    else if (!strcmp(argv[1], "failure"))
        Failure();
    else if (!strcmp(argv[1], "concurrent"))
        Concurrent();
    else
        return 1;
    for (uint32_t i = TS_End; i < sizeof(NOR); i++)
        CHECK(NOR[i] == 0xff);
    return 0;
}
