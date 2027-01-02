/** @file storage_test.cpp @author zzm @brief NOR 故障注入与真实 FlashDB/FAL 集成回归。 */
#include "bsp_w25q64jv.h"
#include "bsp_bmi088.h"
#include "bsp_power.h"
#include "storage_internal.h"
#include "sys_blackbox.h"
#include "bb02.h"
#include "sys_event.h"
#include "sys_health.h"
#include "sys_status.h"
#include "sys_init.h"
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
static constexpr uint32_t TS_End = 0x370000U;
static uint32_t Cut = UINT32_MAX;
static uint32_t Erases, Writes, Reads;
static bool Delay, Fail_Read, Fail_Erase;
uint64_t Now;
Class_NOR BSP_W25Q64JV;
extern Struct_Sys_Crash_Record Fault_Record;

static bool Exporting, Drop_Power;
bool Sys_Safety_Is_Exporting() { return Exporting; }
unsigned int System_Get_Init_Errors() { return 0U; }

static float Bus_Voltage = 24.0f;
bool Hil_Power::Get_Power_Voltage(float *voltage, uint64_t *stamp) const
{
    *voltage = Bus_Voltage;
    *stamp = Now;
    return true;
}

bool Hil_IMU::Get_Health_Snapshot(Struct_BMI088_Health_Snapshot &imu, uint64_t &stamp) const
{
    imu = {};
    imu.Published_At_Us = stamp = Now;
    return true;
}

static void Push(uint32_t number)
{
    Struct_Sys_Blackbox_Frame frame = {};
    frame.Timestamp_us = (uint64_t) number * 2000U;
    frame.Channel_Mask = 1U;
    frame.Values[0] = (float) number;
    frame.Channel_Mask=0x7ff;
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
    if (Drop_Power && address >= TS_Start && address < TS_End)
    {
        Drop_Power=false;
        Recording_Observe_Power(Now,false);
    }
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

static void Start()
{
    CHECK(SYS_Blackbox.Start_Run());
    CHECK(Sys_Storage_Service());
    CHECK(Storage_Run_Active());
}

static uint32_t First, Last, Total;
static fdb_time_t Time;
static fdb_time_t Clock() { return 1; }
static bool Read_Batch(fdb_tsl_t tsl, void *arg)
{
    if (tsl->status!=FDB_TSL_WRITE) return false;
    uint8_t data[BB02_BLOCK_LIMIT]={};
    struct fdb_blob blob;
    CHECK(tsl->time>Time && tsl->log_len<=sizeof data);
    Time=tsl->time;
    fdb_tsl_to_blob(tsl,fdb_blob_make(&blob,data,sizeof data));
    CHECK(fdb_blob_read((fdb_db_t)arg,&blob)==tsl->log_len);
    Struct_BB02_Block b;
    CHECK(BB02_Decode(data,tsl->log_len,&b));
    if (b.Run_Id!=Storage_Run_Id()) return false;
    if (!Total) First=b.First_Seq;
    else CHECK(b.First_Seq>Last);
    Last=b.First_Seq+b.Count-1;
    Total+=b.Count;
    unsigned offset=32;
    for (unsigned i=0; i<b.Count; ++i)
    {
        uint16_t mask;
        uint32_t dt;
        float value;
        memcpy(&dt,data+offset,4);
        memcpy(&mask,data+offset+4,2);
        memcpy(&value,data+offset+8,4);
        CHECK((mask==1 || mask==0x7ff) && (uint64_t)value*2000==b.First_us+dt);
        offset+=8+(mask==1 ? 4 : 44);
    }
    CHECK(offset+4==tsl->log_len);
    return false;
}

static void Read_Back()
{
    CHECK(Sys_Storage_Acquire_External_Read(0));
    struct fdb_tsdb db = {};
    db.parent.not_formatable = true;
    CHECK(fdb_tsdb_init(&db, "verify",Storage_Run_Bank() ? "wave_b":"wave_a",Clock,1920,nullptr)==FDB_NO_ERR);
    First=Last=Total=0;
    Time=0;
    fdb_tsl_iter(&db,Read_Batch,&db.parent);
    CHECK(fdb_tsdb_deinit(&db)==FDB_NO_ERR);
    Sys_Storage_Release_External_Read();
}

static void Drain()
{
    while (Sys_Storage_Service())
    {
    }
}

static Struct_Sys_Event_Page Event_Page(unsigned number)
{
    Struct_Sys_Event_Page page = {};
    page.Number = number;
    bool success = false;
    CHECK(Sys_Storage_Request(SYS_STORAGE_READ_EVENTS, &page));
    CHECK(Sys_Storage_Service() && Sys_Storage_Poll(&success) && success);
    return page;
}

static void Events()
{
    Now=8000;
    CHECK(SYS_Event.Record(101,1)); // before mount, tagged as startup
    Boot();
    CHECK(fal_partition_find("event_log")->offset==0x7b0000);
    CHECK(fal_partition_find("startup_log")->offset==0x7fe000);
    CHECK(!Sys_Storage_Request(SYS_STORAGE_READ_EVENTS));
    const uint32_t io=Reads+Writes+Erases;
    for (unsigned i=2;i<=64;++i) CHECK(SYS_Event.Record(101,i));
    CHECK(!SYS_Event.Record(102) && Sys_Event_Get_Stats().Dropped==1);
    CHECK(io==Reads+Writes+Erases);
    Drain();
    auto page=Event_Page(1);
    CHECK(page.Count==6 && page.Items[0].Argument==64 && page.Items[5].Argument==59);
    CHECK(Event_Page(11).Items[3].Timestamp_us==8000 && !Event_Page(12).Count);
    CHECK(Sys_Storage_Acquire_External_Read(0));
    CHECK(SYS_Event.Record(103,42) && !Sys_Storage_Service());
    Sys_Storage_Release_External_Read();
    Drain();
    Boot();
    Struct_Sys_Event latest;
    CHECK(Sys_Event_Get_Last(&latest) && latest.Argument==42 && latest.Session==0);
    CHECK(SYS_Event.Record(104));
    Cut=63;
    CHECK(!Sys_Storage_Service() && !Sys_Event_Get_Stats().Ready);
    Cut=UINT32_MAX;
    Boot();
    CHECK(Sys_Event_Get_Stats().Invalid==1 && Sys_Event_Get_Stats().Saved==65);
    CHECK(SYS_Event.Record(105));
    Drain();
    CHECK(Sys_Event_Get_Last(&latest) && latest.Sequence==67);
    NOR[0x7fe000+66*64+20]^=1;
    Boot();
    CHECK(Sys_Event_Get_Stats().Invalid==2 && Sys_Event_Get_Stats().Saved==65);
    Start();
    CHECK(Sys_Event_Get_Stats().Session==1 && Sys_Event_Get_Stats().Saved==0);
    for (unsigned i=1;i<=2500;++i)
    {
        CHECK(SYS_Event.Record(106,i));
        Drain();
    }
    CHECK(Sys_Event_Get_Stats().Saved==2500-128);
    CHECK(Event_Page(1).Items[0].Argument==2500);
    CHECK(Event_Page(396).Items[1].Argument==129);
    Fail_Erase=true;
    Request(SYS_STORAGE_CLEAR_EVENTS,false);
    Fail_Erase=false;
    CHECK(Sys_Event_Get_Last(&latest) && latest.Argument==2500);
    const uint32_t crc=Sys_Fault_Compute_CRC32(NOR+0x7b0000,FAL_EVENT_BYTES/2);
    for (unsigned i=0;i<3;++i)
    {
        Boot();
        CHECK(SYS_Event.Warn("USB only"));
        Drain();
        CHECK(Sys_Event_Get_Last(&latest) && latest.Argument==2500 && latest.Session==1);
        CHECK(Sys_Event_Get_Last(&latest,false,SYS_EVENT_STARTUP) && latest.Kind==SYS_EVENT_WARN);
        Request(SYS_STORAGE_CLEAR_EVENTS,false);
    }
    Start();
    CHECK(SYS_Event.Error("motor",-31));
    Drain();
    CHECK(Sys_Event_Get_Last(&latest,true) && latest.Session==2);
    char text[33];
    int32_t arg;
    CHECK(Sys_Event_Read_Text(latest,text,&arg) && !strcmp(text,"motor") && arg==-31);
    Request(SYS_STORAGE_CLEAR_EVENTS);
    CHECK(!Sys_Event_Get_Last(&latest) && Sys_Event_Get_Stats().Remaining==2432);
    CHECK(Sys_Event_Get_Last(&latest,false,SYS_EVENT_PREVIOUS) && latest.Argument==2500);
    CHECK(Sys_Fault_Compute_CRC32(NOR+0x7b0000,FAL_EVENT_BYTES/2)==crc);
}

static void Hold()
{
    Boot();
    CHECK(!SYS_Blackbox.Set_Snapshot_Window(14000,0));
    CHECK(SYS_Blackbox.Set_Snapshot_Window(100,100));
    CHECK(!SYS_Blackbox.Trigger("standby"));
    Start();
    Struct_Sys_Health h={};
    h.IMU.State=h.Power.State=h.Flash.State=HEALTH_OK;
    h.Power_Voltage_V=24.0f;
    h.Safe_To_Run=1;
    for (unsigned i=1;i<=100;++i)
    {
        Now=i*2000;
        Push(i);
        Drain();
    }
    h.Updated_At_us=Now;
    Sys_Event_Observe_Health(h);
    h.Safe_To_Run=0;
    h.Power_Voltage_V=16.5f;
    h.Power.State=HEALTH_FAULT;
    h.Power.Reason=HEALTH_REASON_UNDERVOLTAGE;
    Sys_Event_Observe_Health(h);
    CHECK(Sys_Recording_Status().Snapshot_Busy && !Sys_Blackbox_Is_Frozen());
    CHECK(!SYS_Blackbox.Trigger("repeat"));
    Drain();
    CHECK(Sys_Event_Get_Stats().Saved==2);
    for (unsigned i=101;i<=501;++i)
    {
        Now=i*2000;
        Push(i);
        Drain();
    }
    Now+=50000;
    Drain();
    Struct_Snapshot_Info snap;
    CHECK(!Sys_Recording_Status().Snapshot_Busy && Sys_Snapshot_Get(0,&snap));
    CHECK(snap.Id==1 && !snap.Partial && snap.Bytes>4096 && !strcmp(snap.Reason,"HEALTH_STOP"));
    const uint32_t before = Reads + Writes + Erases;
    CHECK(!Sys_Snapshot_Find_Health(0, h.Updated_At_us, &snap));
    CHECK(!Sys_Snapshot_Find_Health(1, h.Updated_At_us, nullptr));
    CHECK(!Sys_Snapshot_Find_Health(2, h.Updated_At_us, &snap));
    CHECK(!Sys_Snapshot_Find_Health(1, h.Updated_At_us + 1U, &snap));
    CHECK(!Sys_Snapshot_Find_Health(1, h.Updated_At_us + (1ULL << 32), &snap));
    CHECK(Sys_Snapshot_Find_Health(1, h.Updated_At_us, &snap) && snap.Id == 1 && !snap.Partial);
    CHECK(Reads + Writes + Erases == before);
    CHECK(!Sys_Blackbox_Is_Frozen() && Storage_Run_Id()==1);
    Read_Back();
    CHECK(Total==501);
    const uint32_t crc=Sys_Fault_Compute_CRC32(NOR+TS_Start,FAL_WAVE_BYTES);
    for (unsigned i=0;i<3;++i)
    {
        Boot();
        Struct_Sys_Blackbox_Frame f={};
        for (unsigned n=0;n<150000;++n) CHECK(!Sys_Blackbox_Push(&f));
        CHECK(SYS_Event.Warn("standby"));
        Drain();
        CHECK(Sys_Snapshot_Get(0,&snap) && snap.Id==1);
    }
    CHECK(crc==Sys_Fault_Compute_CRC32(NOR+TS_Start,FAL_WAVE_BYTES));
    Start();
    CHECK(Sys_Recording_Status().Bank==1);
    Push(502);
    Now+=40000;
    Drain();
    CHECK(crc==Sys_Fault_Compute_CRC32(NOR+TS_Start,FAL_WAVE_BYTES));
    CHECK(SYS_Blackbox.Trigger("cut"));
    CHECK(Sys_Storage_Service());
    Boot();
    CHECK(Sys_Snapshot_Get(0,&snap) && snap.Partial && snap.Id==2);
    CHECK(!Sys_Snapshot_Find_Health(snap.Run_Id, snap.Trigger_us, &snap)); // 手动快照
    CHECK(Sys_Snapshot_Get(1,&snap) && snap.Id==1);

    // 两次运行在开机后的同一时刻发生故障，保留事件必须指向各自的快照。
    Start();
    for (unsigned i = 1; i <= 160; ++i)
    {
        Now = 2000ULL * i;
        Push(i);
        if (Now == h.Updated_At_us)
            Snapshot_Trigger_Health(Now);
        Drain();
    }
    Boot();
    const uint32_t io = Reads + Writes + Erases;
    CHECK(Sys_Snapshot_Find_Health(3, h.Updated_At_us, &snap) && snap.Id == 3 && !snap.Partial);
    CHECK(Sys_Snapshot_Find_Health(1, h.Updated_At_us, &snap) && snap.Id == 1 && !snap.Partial);
    CHECK(Reads + Writes + Erases == io);
}

static void Switch()
{
    Boot();
    CHECK(!SYS_Blackbox.Set_Sample_Rate(1001));
    Drop_Power=true;
    for (unsigned i=0;i<6;++i)
    {
        Now+=50000;
        Recording_Observe_Power(Now,true);
        Drain();
    }
    CHECK(!Drop_Power && !Storage_Run_Active() && !Storage_Run_Id());
    for (unsigned i=0;i<3;++i)
    {
        for (unsigned j=0;j<6;++j)
        {
            Now+=50000;
            Recording_Observe_Power(Now,j!=2);
            Drain();
        }
        CHECK(!Storage_Run_Active());
        Now+=50000;
        Recording_Observe_Power(Now,false);
    }
    for (unsigned i=0;i<6;++i)
    {
        Now+=50000;
        Recording_Observe_Power(Now,true);
        Drain();
    }
    CHECK(Storage_Run_Active() && Storage_Run_Id()==1 && Storage_Run_Bank()==0);
    Push(1);
    Drain();
    CHECK(SYS_Blackbox.Start_Run());
    Drain();
    CHECK(Storage_Run_Id()==1);
    for (unsigned i=0;i<2;++i)
    {
        Boot();
        CHECK(Storage_Run_Id()==i+1 && !Storage_Run_Active());
        CHECK(SYS_Blackbox.Set_Mode(BLACKBOX_MANUAL));
        for (unsigned j=0;j<20;++j)
        {
            Now+=50000;
            Recording_Observe_Power(Now,true);
            Drain();
        }
        CHECK(!Storage_Run_Active());
        const unsigned addr=TS_Start+Storage_Run_Bank()*FAL_WAVE_BYTES;
        const auto crc=Sys_Fault_Compute_CRC32(NOR+addr,FAL_WAVE_BYTES);
        Start();
        CHECK(Storage_Run_Id()==i+2 && Storage_Run_Bank()==(i^1U));
        Push(i+2);
        Drain();
        CHECK(Sys_Fault_Compute_CRC32(NOR+addr,FAL_WAVE_BYTES)==crc);
    }
    Boot();
    Cut=100; // Interruption during commit to the alternate directory.
    CHECK(SYS_Blackbox.Start_Run());
    Drain();
    CHECK(Sys_Recording_Status().Error);
    Cut=UINT32_MAX;
    Boot();
    CHECK(Storage_Run_Id()==3 && Storage_Run_Bank()==0);
    Start();
    CHECK(Storage_Run_Id()==4);
}

// Separate test processes only exchange the simulated NOR, never RAM or globals.
static void Save_Incident()
{
    Boot();
    Start();
    SYS_Status.Init();
    Now = 50000;
    CHECK(SYS_Status.Update() == HEALTH_OK);
    Push(1);
    Drain();
    Now += 50000;
    Bus_Voltage = 16.75f;
    CHECK(SYS_Status.Update() == HEALTH_FAULT);
    CHECK(Sys_Event_Get_Stats().Pending == 2);
    Push(2);
    Drain();
    CHECK(Sys_Recording_Status().Snapshot_Busy && !Sys_Blackbox_Is_Frozen());
    FILE *file = fopen("incident.bin", "wb");
    CHECK(file && fwrite(NOR, 1, sizeof(NOR), file) == sizeof(NOR));
    CHECK(!fclose(file));
}

static void Reboot_Incident()
{
    FILE *file = fopen("incident.bin", "rb");
    CHECK(file && fread(NOR, 1, sizeof(NOR), file) == sizeof(NOR));
    CHECK(!fclose(file));
    Boot();
    CHECK(SYS_Blackbox.Set_Mode(BLACKBOX_MANUAL));
    SYS_Status.Init();
    for (unsigned i = 0; i < 100; ++i)
    {
        Now += 50000;
        CHECK(SYS_Status.Update() == HEALTH_OK && Sys_Health_Is_Safe());
        CHECK(Sys_Blackbox_Is_Protected() && !Storage_Run_Active());
        Drain();
    }
    CHECK(Sys_Event_Get_Stats().Saved == 2 && Sys_Event_Get_Stats().Session == 1);
    Struct_Sys_Event event;
    CHECK(Sys_Event_Get_Last(&event, true) && event.Code == HEALTH_REASON_UNDERVOLTAGE);
    CHECK(event.Session == 1 && event.Timestamp_us == 100000 && event.Voltage_V == 16.75f);
    Struct_Snapshot_Info snapshot;
    CHECK(Sys_Snapshot_Find_Health(event.Session, event.Timestamp_us, &snapshot));
    CHECK(snapshot.Id == 1 && snapshot.Partial && snapshot.Bytes == 0);
    Read_Back();
    CHECK(Total == 2 && Last == 2);
}

static void Ring()
{
    Boot();
    Start();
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
    CHECK(stats.Flushed_Count == 1024 && stats.TSDB_Used_Bytes > 52000);
    Read_Back();
    CHECK(Total == 1024 && Last == 1025);
    Boot();
    Start();
    Push(1025);
    Drain();
    Read_Back();
    CHECK(Last == 1 && Total==1);
    Request(SYS_STORAGE_CLEAR_BLACKBOX);
    Read_Back();
    CHECK(Total == 0);
    Sys_Blackbox_Get_Stats(&stats);
    CHECK(stats.TSDB_Used_Bytes == 0);
}

static void Rollover()
{
    Boot();
    Start();
    Delay = true;
    for (uint32_t i = 0; i < 750 && Delay; i++)
    {
        for (uint32_t j = 1; j <= 128; j++)
        {
            Push(i * 128 + j);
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
    Start();
    Push(1);
    Drain();
    for (uint32_t i = 1; i <= 19; i++)
    {
        Fault(i);
        Boot();
        CHECK(!Sys_Fault_Has_Pending_Record() && Sys_Recording_Status().Manual);
        CHECK(Sys_Storage_Get_Crash_Archive_Count() == (i < 16 ? i : 16));
    }
    Boot();
    CHECK(!Storage_Run_Active());
    Read_Back();
    CHECK(Total==1);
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
    Start();
    const struct fal_flash_dev *dev = fal_flash_device_find("w25q64jv");
    CHECK(dev && dev->len == sizeof(NOR) && dev->blk_size == 4096 && dev->write_gran == 1);
    CHECK(dev->ops.erase(1, 4096) < 0 && dev->ops.erase(0, 1) < 0);
    CHECK(fal_partition_find("kv_param")->len == 131072);
    CHECK(fal_partition_find("crash_log")->offset == 0x20000);
    CHECK(fal_partition_find("wave_a")->len == TS_End - TS_Start);
    uint8_t bytes[64];
    CHECK(!Sys_Storage_Read_Partition_Bytes("kv_param", 0, bytes, 1));
    CHECK(Sys_Storage_Acquire_External_Read(0));
    CHECK(!Sys_Storage_Acquire_External_Read(0));
    std::thread other(Other_Reader);
    other.join();
    CHECK(Now == 3000);
    CHECK(Sys_Storage_Read_Partition_Bytes("wave_a", 0, bytes, sizeof(bytes)));
    CHECK(memcmp(bytes, NOR + TS_Start, sizeof(bytes)) == 0);
    CHECK(!Sys_Storage_Read_Raw_Partition("crash_log", 65535, bytes, 2));
    CHECK(!Sys_Storage_Read_Raw_Partition("crash_log", UINT32_MAX, bytes, 2));
    CHECK(!Sys_Storage_Read_Raw_Partition("unknown", 0, bytes, 1));
    Now=60000;
    Push(1);
    CHECK(!Sys_Storage_Service() && !Sys_Param_Save_All() && !Sys_Blackbox_Clear());
    Sys_Storage_Release_External_Read();
    Request(SYS_STORAGE_PAUSE_FOR_MSC);
    CHECK(!Sys_Storage_Service());
    CHECK(Sys_Storage_Read_Partition_Bytes("crash_log", 0, bytes, 1) && bytes[0] == 255);
    Sys_Storage_Release_External_Read();
    CHECK(Sys_Storage_Service());
    CHECK(Sys_Storage_Read_Raw_Partition("wave_a", 4096 - 88, bytes, 64));
    uint32_t magic;
    memcpy(&magic, bytes, sizeof(magic));
    CHECK(magic == 0x32304242U);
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
    // No directory and nonblank log media: use A automatically on the first run.
    memset(NOR+0x7fc000,0xff,8192);
    NOR[TS_Start+1]=0x65;
    uint32_t before=Erases;
    Boot();
    CHECK(!Sys_Recording_Status().Error && Erases==before);
    CHECK(Sys_Storage_Read_Latest_Crash(&record) && record.Fault_LR==11);
    CHECK(Sys_Storage_Get_Crash_Archive_Count()==2);
    Start();
    Push(1);
    Drain();
    Read_Back();
    CHECK(Total==1);
    Cut=48;
    Push(2);
    CHECK(!Sys_Storage_Service() && Sys_Blackbox_Is_Frozen());
    Cut=UINT32_MAX;
    Boot();
    Read_Back();
    CHECK(Total==1 && Last==1);
    Start();
    Push(2);
    Drain();
    Read_Back();
    CHECK(Total==1 && Last==1);
    Boot();
    NOR[TS_Start+1]^=1;
    before=Erases;
    CHECK(SYS_Blackbox.Start_Run());
    Drain();
    CHECK(Sys_Recording_Status().Error && Erases==before && !Storage_Run_Active());
}
static std::atomic<bool> Done;
static void Produce()
{
    for (uint32_t i = 1; i <= 50000; i++)
    {
        Struct_Sys_Blackbox_Frame frame = {};
        frame.Timestamp_us = (uint64_t) i * 2000U;
        frame.Values[0] = (float) i;
        frame.Channel_Mask=1;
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
    Start();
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

// Same golden block as the independent Python encoder in docs/architecture/blackbox_bb02.md.
static void Codec()
{
    Struct_BB02_Sample frames[20]={};
    for (unsigned i=0; i<20; ++i)
    {
        auto &f=frames[i];
        f.Seq=i+1;
        f.Flags=1;
        f.Timestamp_us=1000+2000*i;
        f.Channel_Mask=12|(i==0 ? 1 : 0)|(i%10==0 ? 48 : 0);
        f.Raw_Data[0]=0x41c20000;
        f.Raw_Data[2]=0x44961000;
        f.Raw_Data[3]=(uint16_t)-523;
        f.Raw_Data[4]=1;
        f.Raw_Data[5]=2;
    }
    uint8_t encoded[BB02_BLOCK_LIMIT];
    uint32_t written=0;
    const uint32_t length=BB02_Encode(encoded,13,0x314888,frames,20,&written);
    CHECK(length==324 && written==20 && !memcmp(encoded+320,"\xe1\x05\xe5\x00",4));
    Struct_BB02_Block block;
    CHECK(BB02_Decode(encoded,length,&block) && block.Count==20 && block.Run_Id==13);
    for (unsigned pos=0; pos<length; ++pos)
    {
        CHECK(!BB02_Decode(encoded,pos,&block));
        encoded[pos]^=1;
        CHECK(!BB02_Decode(encoded,length,&block));
        encoded[pos]^=1;
    }
    frames[1].Seq=3;
    CHECK(BB02_Encode(encoded,13,0x314888,frames,20,&written)==56 && written==1);
    frames[1].Seq=2;
    frames[0].Raw_Data[4]=2;
    CHECK(BB02_Encode(encoded,13,0x314888,frames,20,&written)==324);
    CHECK(!BB02_Decode(encoded,length,&block));
}

static void Snapshots()
{
    Boot();
    Start();
    CHECK(SYS_Blackbox.Set_Snapshot_Window(1000,200));
    for (unsigned i=1;i<=54000;++i)
    {
        Now=2000ULL*i;
        Push(i);
        if (i%750==0) CHECK(SYS_Blackbox.Trigger("motor stuck"));
        if (i%5==0) Drain();
    }
    for (unsigned i=54001;i<=54120;++i)
    {
        Now=2000ULL*i;
        Push(i);
        Drain();
    }
    CHECK(!Sys_Recording_Status().Snapshot_Busy && !Sys_Recording_Status().Snapshot_Dropped);
    for (unsigned pass=0;pass<2;++pass)
    {
        if (pass) Boot();
        unsigned count=0;
        Struct_Snapshot_Info item;
        while (Sys_Snapshot_Get(count,&item))
        {
            CHECK(item.Id==72-count && !item.Partial && item.Run_Id==1 && item.Bytes>=31200);
            ++count;
        }
        CHECK(count>20 && count<40);
    }
    // Verify all committed snapshots including payloads crossing the physical end of the ring.
    bool wrapped=false;
    const uint8_t *snap=NOR+0x6b0000;
    for (unsigned base=0;base<FAL_SNAPSHOT_BYTES;base+=4096)
    {
        if (memcmp(snap+base,"SNP2",4)) continue;
        uint32_t bytes;
        memcpy(&bytes,snap+base+136,4);
        CHECK(bytes>0 && bytes<FAL_SNAPSHOT_BYTES-1024);
        if (base+1024+bytes>FAL_SNAPSHOT_BYTES) wrapped=true;
        for (unsigned pos=0;pos<bytes;)
        {
            uint8_t block[BB02_BLOCK_LIMIT];
            for (unsigned j=0;j<sizeof(block);++j)
                block[j]=snap[(base+1024+pos+j)%FAL_SNAPSHOT_BYTES];
            uint16_t len;
            memcpy(&len,block+4,2);
            Struct_BB02_Block info;
            CHECK(pos+len<=bytes && BB02_Decode(block,len,&info));
            pos+=len;
        }
    }
    CHECK(wrapped);
}

static void Reuse_Old_Logs()
{
    // Old TSDB headers on both sides of the new boundary and a stale EV01 tail.
    for (uint32_t addr=TS_Start; addr<0x7f0000; addr+=FAL_SECTOR_SIZE)
        memcpy(NOR+addr+4,"TSL0",4);
    memcpy(NOR+TS_Start+90,"10BB",4);
    memcpy(NOR+0x7f0000+60,"EV01",4);
    NOR[0x7fffff]=0x00;
    const auto original=Sys_Fault_Compute_CRC32(NOR+TS_Start,sizeof NOR-TS_Start);
    Exporting=true;
    Boot();
    CHECK(!Storage_Run_Active() && !Sys_Blackbox_Start_Run() && !Sys_Storage_Service());
    CHECK(original==Sys_Fault_Compute_CRC32(NOR+TS_Start,sizeof NOR-TS_Start));
    Exporting=false;
    const auto kv_crash=Sys_Fault_Compute_CRC32(NOR,TS_Start);
    const auto b=Sys_Fault_Compute_CRC32(NOR+TS_End,FAL_WAVE_BYTES);
    CHECK(SYS_Event.Info("waiting"));
    for (unsigned n=0;n<6;++n)
    {
        Now+=50000;
        Recording_Observe_Power(Now,true);
        Drain();
    }
    CHECK(Storage_Run_Active() && Storage_Run_Id()==1 && Storage_Run_Bank()==0);
    CHECK(SYS_Event.Info("run A"));
    Push(1);
    Drain();
    Read_Back();
    CHECK(Total==1 && Sys_Event_Get_Stats().Saved==1);
    CHECK(b==Sys_Fault_Compute_CRC32(NOR+TS_End,FAL_WAVE_BYTES));
    const auto a=Sys_Fault_Compute_CRC32(NOR+TS_Start,FAL_WAVE_BYTES);
    Boot();
    CHECK(!Storage_Run_Active() && !Sys_Recording_Status().Error);
    Start();
    CHECK(Storage_Run_Id()==2 && Storage_Run_Bank()==1);
    CHECK(SYS_Event.Info("run B"));
    Push(2);
    Drain();
    Read_Back();
    CHECK(Total==1 && Sys_Event_Get_Stats().Saved==1);
    CHECK(Sys_Event_Get_Stats(SYS_EVENT_PREVIOUS).Saved==1);
    CHECK(a==Sys_Fault_Compute_CRC32(NOR+TS_Start,FAL_WAVE_BYTES));
    CHECK(kv_crash==Sys_Fault_Compute_CRC32(NOR,TS_Start));
}

static void Boot_Export()
{
    Exporting=true;
    Boot();
    CHECK(!Sys_Recording_Status().Error);
    CHECK(SYS_Event.Info("usb") && !Sys_Storage_Service());
    for (uint32_t addr=TS_Start;addr<sizeof NOR;++addr) CHECK(NOR[addr]==0xff);
    Exporting=false;
    Drain();
    Boot();
    CHECK(!Sys_Recording_Status().Error && Sys_Event_Get_Stats().Saved==1);
    for (unsigned i=0;i<56;++i) CHECK(SYS_Event.Info("debug"));
    CHECK(!SYS_Event.Info("overflow") && SYS_Event.Error("fault"));
    Drain();
    CHECK(Sys_Event_Get_Stats().Dropped==1);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    memset(NOR, 0xff, sizeof(NOR));
    if (!strcmp(argv[1], "event_save")) { Save_Incident(); return 0; }
    if (!strcmp(argv[1], "event_reboot")) { Reboot_Incident(); return 0; }
    if (!strcmp(argv[1], "codec")) { Codec(); return 0; }
    if (!strcmp(argv[1], "snapshots")) { Snapshots(); return 0; }
    if (!strcmp(argv[1], "reuse_old_logs")) { Reuse_Old_Logs(); return 0; }
    if (!strcmp(argv[1], "boot_export")) { Boot_Export(); return 0; }
    if (!strcmp(argv[1], "switch")) { Switch(); return 0; }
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
    else if (!strcmp(argv[1], "events"))
        Events();
    else if (!strcmp(argv[1], "hold"))
        Hold();
    else
        return 1;
    if (!strcmp(argv[1],"rollover") || !strcmp(argv[1],"concurrent"))
        for (uint32_t i=TS_End;i<0x7fc000;++i) CHECK(NOR[i]==0xff);
    return 0;
}
