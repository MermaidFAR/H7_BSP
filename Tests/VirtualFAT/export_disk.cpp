/** @file export_disk.cpp @author zzm @brief Real FlashDB + NOR model + BOT. */
#include "bsp_w25q64jv.h"
#include "sys_blackbox.h"
#include "sys_event.h"
#include "sys_health.h"
#include "sys_param.h"
#include "sys_storage.h"
#include "sys_virtual_fat.h"
#include "stm32h7xx.h"
#include "cmsis_os2.h"
#include <cassert>
#include <cstring>
#include <fstream>
#include <vector>

uint64_t Now;
extern "C" { osThreadId_t StorageTaskHandle; }
bool Running;
bool Sys_Health_Is_Safe(void) { return Running; }
Class_NOR BSP_W25Q64JV;
static uint8_t NOR[8388608];
static unsigned Reads;
static Struct_Sys_Health Health;

bool Class_NOR::Read_Data(void *dst, uint32_t address, uint32_t length)
{
    assert(!Test_IPSR && length <= sizeof(NOR) && address <= sizeof(NOR) - length);
    ++Reads;
    memcpy(dst, NOR + address, length);
    return true;
}
bool Class_NOR::Write_Data(const void *src, uint32_t address, uint32_t length)
{
    assert(length <= sizeof(NOR) && address <= sizeof(NOR) - length);
    for (unsigned i = 0; i < length; ++i)
    {
        const uint8_t b = ((const uint8_t *) src)[i];
        assert((NOR[address + i] & b) == b);
        NOR[address + i] = b;
    }
    return true;
}
bool Class_NOR::Erase_Sector(uint32_t address)
{
    assert(address % 4096 == 0 && address < sizeof(NOR));
    memset(NOR + address, 0xff, 4096);
    return true;
}
bool Sys_Health_GetSnapshot(Struct_Sys_Health *out)
{
    *out = Health;
    return true;
}

void Check_USB(bool mounted);

int main()
{
    StorageTaskHandle = osThreadGetId();
    memset(NOR, 0xff, sizeof(NOR));
    uint32_t rate = 500;
    Struct_Sys_Param_Desc param = {"rate", SYS_PARAM_TYPE_UINT32, &rate, 4, 1, 1000, nullptr};
    assert(Sys_Param_Register(&param, 1));
    Sys_Fault_Init();
    assert(Sys_Storage_Init());
    Health.ABI_Version = SYS_HEALTH_ABI_VERSION;
    Health.Power_Voltage_V = 24.125f;
    Health.IMU.State = HEALTH_OK;
    Health.Flash.State = HEALTH_WARN;
    Health.Flash.Reason = 4;
    Health.Online_Device_Count = 7;
    Health.Offline_Device_Count = 1;
    for (unsigned i = 0; i < SYS_PROFILE_MAX_SLOTS; ++i)
        Health.Profile[i] = {i, i + 10, i + 20, 0, i + 30, 0};

    assert(SYS_Blackbox.Start_Run() && Sys_Storage_Service());
    Struct_Sys_Blackbox_Frame frame = {};
    for (unsigned n = 1; n <= 100; ++n)
    {
        frame.Timestamp_us = n * 2000;
        frame.Flags = n & 1;
        frame.Channel_Mask = 0x7ff;
        for (unsigned i = 0; i < 11; ++i)
            frame.Values[i] = (float)n - (float)i / 4;
        assert(Sys_Blackbox_Push(&frame));
    }
    Now = 123456;
    assert(SYS_Event.Record(101, 42));
    Health.Updated_At_us = Now;
    Health.Power_Voltage_V = 16.75f;
    Health.Power.State = HEALTH_FAULT;
    Health.Power.Reason = HEALTH_REASON_UNDERVOLTAGE;
    Sys_Event_Observe_Health(Health);
    Health.Power = {};
    Health.Power_Voltage_V = 24.125f;
    while (Sys_Storage_Service()) {}
    Now = 210000;
    assert(SYS_Event.Warn("电机超温", -3));
    assert(SYS_Blackbox.Set_Snapshot_Window(250,0));
    assert(SYS_Blackbox.Trigger("test"));
    while (Sys_Storage_Service()) {}
    Struct_Snapshot_Info snap;
    assert(Sys_Snapshot_Get(0,&snap) && snap.Bytes>4096 && snap.Id==1);
    Sys_Fault_Handle_Exception(0x1234, 0x20000000, 3);
    Sys_Fault_Init();
    assert(Sys_Storage_Init());
    uint32_t blocks;
    uint16_t size;
    Sys_Virtual_FAT_Get_Capacity(&blocks, &size);
    assert(size == 512 && blocks < 65536);
    std::vector<uint8_t> image(blocks * size);
    const unsigned before = Reads;
    assert(!Sys_Virtual_FAT_Is_Ready() && !Sys_Virtual_FAT_Stop_Required());
    assert(!Sys_Virtual_FAT_Read_Sector(0, image.data(), 1));
    assert(!Sys_Virtual_FAT_Write_Sector(0, image.data(), 1));
    Check_USB(false);
    Current = &Client;
    Running = true;
    assert(!Sys_Virtual_FAT_Set_Export_Mode(true));
    Running = false;
    Test_IPSR = 1;
    assert(!Sys_Virtual_FAT_Set_Export_Mode(true));
    Test_IPSR = 0;
    assert(Reads == before);
    assert(Sys_Virtual_FAT_Set_Export_Mode(true));
    assert(!Sys_Virtual_FAT_Read_Sector(0, image.data(), 1));
    Current = &Worker;
    rate = 111;
    Health.Power_Voltage_V = 15;
    assert(Sys_Virtual_FAT_Set_Export_Mode(true));
    assert(Sys_Virtual_FAT_Is_Ready() && Sys_Virtual_FAT_Stop_Required());
    assert(!Sys_Storage_Acquire_External_Read(0) && !Sys_Storage_Service());
    assert(!Sys_Virtual_FAT_Write_Sector(1, image.data(), 1));
    assert(!Sys_Virtual_FAT_Read_Sector(blocks - 1, image.data(), 2));
    assert(!Sys_Virtual_FAT_Read_Sector(UINT32_MAX, image.data(), 1));
    assert(!Sys_Virtual_FAT_Read_Sector(0, nullptr, 1));
    assert(!Sys_Virtual_FAT_Read_Sector(0, image.data(), 0));
    assert(!Sys_Virtual_FAT_Read_Sector(0, image.data(), UINT32_MAX));
    Test_IPSR = 1;
    assert(!Sys_Virtual_FAT_Read_Sector(0, image.data(), 1));
    Test_IPSR = 0;
    Check_USB(true);
    assert(Sys_Virtual_FAT_Read_Sector(0, image.data(), blocks));
    std::ofstream("disk.img", std::ios::binary).write((char *)image.data(), image.size());
    std::ofstream("expected.bin", std::ios::binary).write((char *)NOR + 0x30000, 3328 * 1024);
    Current = &Client;
    assert(Sys_Virtual_FAT_Set_Export_Mode(false));
    Current = &Worker;
    assert(!Sys_Virtual_FAT_Is_Ready() && !Sys_Virtual_FAT_Stop_Required());
    assert(!Sys_Virtual_FAT_Read_Sector(0, image.data(), 1));
    assert(Sys_Storage_Acquire_External_Read(0));
    Sys_Storage_Release_External_Read();
    assert(Sys_Storage_Request(SYS_STORAGE_CLEAR_CRASH) && Sys_Storage_Service());
    bool ok;
    assert(Sys_Storage_Poll(&ok) && ok);
    Sys_Virtual_FAT_Boot_Export();
    assert(Sys_Virtual_FAT_Stop_Required());
    Sys_Virtual_FAT_Service();
    assert(Sys_Virtual_FAT_Read_Sector(0, image.data(), 64));
    std::ofstream("remount.img", std::ios::binary).write((char *)image.data(), 64 * size);
    assert(Sys_Virtual_FAT_Set_Export_Mode(false));
    Sys_Blackbox_Set_Frozen(false);
    frame.Timestamp_us = 220000;
    assert(!Sys_Blackbox_Push(&frame));
    assert(SYS_Blackbox.Start_Run() && Sys_Storage_Service());
    Now=300000;
    assert(Sys_Blackbox_Push(&frame) && Sys_Storage_Service());
    assert(Sys_Recording_Status().Bank==1);
    // Even on reused media the exporter presents a single A/B layout.
    memset(NOR+0x30000,0xff,sizeof NOR-0x30000);
    NOR[0x30000]=0x35;
    NOR[0x7fffff]=0x5a;
    assert(Sys_Storage_Init() && !Sys_Recording_Status().Error);
    assert(Sys_Virtual_FAT_Set_Export_Mode(true));
    assert(Sys_Virtual_FAT_Read_Sector(0,image.data(),blocks));
    std::ofstream("reused.img",std::ios::binary).write((char *)image.data(),image.size());
    assert(Sys_Virtual_FAT_Set_Export_Mode(false));
}
