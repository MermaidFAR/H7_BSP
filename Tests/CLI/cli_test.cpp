/** @file cli_test.cpp @author zzm @brief End-to-end command, control and simulated NOR tests. */
#include "sys_cli.h"
#include "sys_control.h"
#include "sys_event.h"
#include "sys_identification.h"
#include "sys_period.h"
#include "sys_storage_service.h"
#include "sys_health.h"
#include "sys_blackbox.h"
#include "bb02.h"
#include "sys_param.h"
#include "sys_storage.h"
#include "sys_virtual_fat.h"
#include "bsp_can.h"
#include "bsp_w25q64jv.h"
#include "erictool.h"
#include "embedded_cli.h"
extern "C" {
#include "fal.h"
}
#include "user_task.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>

uint64_t Now = 10000;
uint32_t Test_IPSR;
volatile bool init_finished = true;
static unsigned MSC_Polls;
extern "C" void USB_MSC_Poll() { ++MSC_Polls; }
extern "C" { osThreadId_t StorageTaskHandle = &Worker; }
volatile Struct_Sys_Health SYS_Health;
Class_NOR BSP_W25Q64JV;
static uint8_t NOR[8388608];
static bool Safe = true;
static std::string Output, RTT;
static unsigned Busy, CDC_Packets, Win_Packets;
static USB_Callback Receive;
static uint32_t Rate = 1;
static float Gain = 1.25f;

bool Class_NOR::Read_Data(void *dst, uint32_t address, uint32_t size)
{
    assert(size <= sizeof(NOR) && address <= sizeof(NOR) - size);
    memcpy(dst, NOR + address, size);
    return true;
}
bool Class_NOR::Write_Data(const void *src, uint32_t address, uint32_t size)
{
    assert(size <= sizeof(NOR) && address <= sizeof(NOR) - size);
    for (unsigned i = 0; i < size; ++i)
    {
        const uint8_t byte = ((const uint8_t *) src)[i];
        assert((NOR[address+i] & byte) == byte);
        NOR[address+i] = byte;
    }
    return true;
}
bool Class_NOR::Erase_Sector(uint32_t address)
{
    assert(address < sizeof(NOR) && address % 4096 == 0);
    memset(NOR + address, 0xff, 4096);
    return true;
}

static unsigned Test_Motors;
static bool Health_Unavailable;
static Struct_Sys_Health Demo_Health;
bool Sys_Health_Is_Safe() { return Safe; }
bool Sys_Health_GetSnapshot(Struct_Sys_Health *h)
{
    if (Demo_Health.Device_Count)
    {
        *h = Demo_Health;
        Sys_Profile_Get_All(h->Profile);
        return true;
    }
    *h = {};
    h->ABI_Version = SYS_HEALTH_ABI_VERSION;
    h->Overall_State = h->IMU.State = h->Flash.State = HEALTH_OK;
    h->Power_Voltage_V = SYS_Health.Power_Voltage_V;
    h->Online_Device_Count = 3;
    h->Device_Count = 3;
    if (Health_Unavailable)
        return false;
    if (Test_Motors)
    {
        h->Device_Count = 1 + Test_Motors;
        h->Device[0].Type = HEALTH_DEVICE_SENSOR;
        for (unsigned i = 1; i <= Test_Motors; ++i)
        {
            auto &d = h->Device[i];
            d.Name = "DJI";
            d.Type = HEALTH_DEVICE_MOTOR;
            d.Id = 0x200 + i;
            d.Enabled = true;
            d.Health = {HEALTH_OK, 0, 2};
        }
        h->Device[2].Health = {HEALTH_OFFLINE, HEALTH_REASON_STALE, 51};
        h->Device[3].Health = {HEALTH_STARTING, HEALTH_REASON_NO_DATA, UINT32_MAX};
    }
    Sys_Profile_Get_All(h->Profile);
    return true;
}
bool USB_MSC_Set_Export_Mode(bool enable) { return Sys_Virtual_FAT_Set_Export_Mode(enable); }
bool USB_MSC_Is_Export_Mode() { return Sys_Virtual_FAT_Is_Ready(); }
void USB_CLI_Set_Rx_Callback(USB_Callback callback) { Receive = callback; }
void USB_Device_Start()
{
    assert(Receive);
    uint8_t cmd[] = "eric winusb\r";
    Receive(cmd, sizeof(cmd) - 1);
}
static void Write(const uint8_t *data, uint16_t size)
{
    assert(size && size <= USB_BUFFER_SIZE);
    Output.append((const char *) data, size);
}
static int Read()
{
    if (RTT.empty()) return -1;
    const int value = RTT.front();
    RTT.erase(0, 1);
    return value;
}
uint8_t USB_CLI_Transmit_Data(const uint8_t *data, uint16_t size)
{
    if (Busy) { --Busy; return USBD_BUSY; }
    Write(data, size);
    return USBD_OK;
}
uint8_t USB_Transmit_Data(uint8_t *, uint16_t) { ++CDC_Packets; return USBD_OK; }
uint8_t USB_WinUSB_Transmit_Data(const uint8_t *, uint16_t size)
{
    ++Win_Packets;
    if (Receive)
    {
        assert(size == 16);
        throw End_Ticks{};
    }
    return USBD_OK;
}

static void Pump(unsigned count = 12)
{
    while (count--) Sys_CLI_Process();
}
static void Expect(const std::string &fragment)
{
    if (Output.find(fragment) == std::string::npos)
    {
        fprintf(stderr, "Missing [%s] in [%s]\n", fragment.c_str(), Output.c_str());
        abort();
    }
}
static void Feed(const std::string &s)
{
    Sys_CLI_Feed_Rx((const uint8_t *) s.data(), s.size());
    Pump();
}
static void Command(const std::string &cmd, const std::string &expected)
{
    Output.clear();
    Feed(cmd + "\r\n");
    Expect(expected);
}
static void Complete(const std::string &cmd)
{
    Current = &Worker;
    assert(Sys_Storage_Service());
    Current = &Client;
    Output.clear();
    Pump();
    Expect("[OK] " + cmd);
}
static void Control(unsigned count)
{
    Ticks = count;
    try { Control_Task(nullptr); }
    catch (End_Ticks &) { assert(!Ticks); }
}

extern "C" bool Device_Publish(float value);
extern "C" bool Device_Record(uint32_t code, uint32_t argument);

static void Flush_Storage()
{
    Current = &Worker;
    while (Sys_Storage_Service()) {}
    Current = &Client;
}

// 向固件注入模拟健康快照。事件、波形、A/B 轮换和命令解析均走实际代码。
static void Demo_Tick(bool offline)
{
    Control(50);
    auto &h = Demo_Health;
    h.Updated_At_us = Now;
    h.Overall_State = offline ? HEALTH_OFFLINE : HEALTH_OK;
    h.Device[1].Health = {h.Overall_State, offline ? (uint32_t) HEALTH_REASON_STALE : 0U, offline ? 51U : 2U};
    h.Offline_Device_Count = offline ? 1 : 0;
    h.Online_Device_Count = h.Device_Count - h.Offline_Device_Count;
    Safe = !offline;
    h.Safe_To_Run = Safe;
    Sys_Event_Observe_Health(h);
    Flush_Storage();
}

static void Demo_Command(const std::string &line, bool local_echo)
{
    Output.clear();
    // 超长行也只交给固件一个无效行，避免长度截断或残余后缀被当作命令。
    Feed(line.size() > 126 ? std::string(127, ' ') + "\r\n" : line + "\r\n");
    Flush_Storage();
    Pump();
    // 本机终端已回显键入的命令，保留固件返回的正文和下一条提示符。
    if (local_echo && Output.rfind(line, 0) == 0)
    {
        // 仅去掉整行回显（允许行尾空格），保留自动补全的后缀和正文。
        const size_t end = Output.find_first_not_of(' ', line.size());
        if (end != std::string::npos && Output.compare(end, 2, "\r\n") == 0)
            Output.erase(0, end + 2);
    }
    std::cout << Output << std::flush;
}

static void Prepare_Demo()
{
    auto &h = Demo_Health;
    h.ABI_Version = SYS_HEALTH_ABI_VERSION;
    h.ABI_Size = sizeof(h);
    h.Power_Voltage_V = SYS_Health.Power_Voltage_V;
    h.Power.State = h.IMU.State = h.Flash.State = HEALTH_OK;
    h.Device_Count = 2;
    for (unsigned i = 0; i < h.Device_Count; ++i)
    {
        auto &d = h.Device[i];
        d.Name = "DJI";
        d.Type = HEALTH_DEVICE_MOTOR;
        d.Id = 0x201 + i;
        d.Enabled = true;
        d.Health = {HEALTH_OK, 0, 2};
    }
    // 第一次运行期间 0x202 离线 200 ms，留足触发后采样时间，再重新挂载同一片模拟 NOR。
    for (unsigned tick = 0; tick < 145; ++tick)
        Demo_Tick(tick >= 120 && tick < 124);
    Current = &Worker;
    assert(Sys_Storage_Init());
    Current = &Client;
    for (unsigned tick = 0; tick < 8; ++tick)
        Demo_Tick(false);
}

// 单独重放相同场景，导出与板上 SNAPSHOT.BIN 相同的原始分区。保留已有文件。
static int Demo_Export(const char *path)
{
    const auto *part = fal_partition_find("snapshot");
    assert(part && part->offset >= 0 && (size_t) part->offset < sizeof(NOR));
    assert(part->len <= sizeof(NOR) - (size_t) part->offset);
    FILE *file = fopen(path, "wbx");
    if (!file)
    {
        perror(path);
        return 1;
    }
    const size_t written = fwrite(NOR + part->offset, 1, part->len, file);
    if (fclose(file) || written != part->len)
    {
        fprintf(stderr, "Incomplete snapshot archive: %s\n", path);
        return 1;
    }
    return 0;
}

// 检查 UTF-8 边框在等宽终端中的实际列数。演示数据只用 ASCII、框线和中文。
static void Check_Box(unsigned expected = 1U, unsigned dividers = 0U)
{
    assert(Output.find_first_of("\033\t") == std::string::npos);
    unsigned width = 0, boxes = 0, max_lines = 0;
    std::string active;
    for (size_t start = 0, end; (end = Output.find("\r\n", start)) != std::string::npos; start = end + 2)
    {
        const std::string row = Output.substr(start, end - start);
        const bool top = row.rfind("  ┌", 0) == 0;
        if (!width && !top) continue;
        const bool bottom = row.rfind("  └", 0) == 0;
        const bool divider = row.rfind("  ├", 0) == 0;
        assert(top || bottom || divider || row.rfind("  │", 0) == 0);
        assert(row.size() >= 3 && row.substr(row.size() - 3) == (top ? "┐" : bottom ? "┘" : divider ? "┤" : "│"));
        unsigned columns = 0;
        // 相邻行的竖线必须落在同一显示列，且上下端点必须连到横线。
        std::string above, below;
        for (size_t i = 0; i < row.size(); ++i)
        {
            const unsigned char c = row[i];
            if ((c & 0xc0U) == 0x80U) continue;
            if (c == 0xe2U && columns > 2U && i + 3U < row.size())
            {
                const std::string mark = row.substr(i, 3);
                if (mark == "│" || mark == "┼" || mark == "┴") above += (char) columns;
                if (mark == "│" || mark == "┼" || mark == "┬") below += (char) columns;
            }
            columns += c >= 0xe3U ? 2U : 1U;
        }
        assert(above == active);
        active = below;
        if (active.size() > max_lines) max_lines = (unsigned) active.size();
        if (top) { assert(width == 0); width = columns; ++boxes; }
        assert(columns == width && columns <= 78U);
        if (bottom) width = 0;
    }
    assert(!width && boxes == expected && active.empty() && max_lines == dividers);
}

static void Demo(bool interactive)
{
    std::cout << "CAT_BSP 本机演示  |  模拟电机与 Flash，退出后数据清空\n"
                 "可输入 motor list、health、help。输入 exit 退出演示。\n\n";
    Pump();
    const std::string prompt = Output;
    std::cout << prompt;
    Demo_Command("event list previous", false);
    Expect("DJI 0x202");
    Expect("OK -> OFFLINE (STALE)");
    Expect("OFFLINE -> OK (was STALE)");
    Expect("Time (s) │   V   │ Source");
    Expect("6.060000 │ 24.50 │ DJI 0x202");
    Check_Box(1, 4);
    Demo_Command("event fault previous", false);
    Expect("LAST FAULT");
    Expect("Time         00:00:06.060");
    Expect("DJI Motor");
    Expect("Snapshot     #1");
    Check_Box();
    Demo_Command("snapshot list", false);
    Expect("ID │   Run │     Time (s) │    Bytes │ Window  │ Trigger");
    Expect("1 │     1 │     6.060000 │");
    Expect("│ full    │ HEALTH_STOP");
    Check_Box(1, 5);
    std::string line;
    while (interactive && std::getline(std::cin, line))
    {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line == "exit") break;
        if (!line.empty())
            Demo_Command(line, true);
        else
            std::cout << prompt << std::flush;
    }
}

static void Events()
{
    Command("event status", "ready=1 session=1 saved=0 remaining=2432");
    Check_Box(1, 1);
    Command("event fault", "No matching event");
    Command("event list 0", "[ERR]");
    Command("event list bad", "[ERR]");
    Struct_Sys_Health h = {};
    h.Power_Voltage_V = 24.5f;
    h.Power.State = h.IMU.State = h.Flash.State = HEALTH_OK;
    h.Device_Count = 2;
    h.Device[0].Name = "Vision";
    h.Device[0].Optional = true;
    h.Device[0].Health.State = HEALTH_OK;
    h.Device[1].Name = "DM";
    h.Device[1].Id = 0x21;
    h.Device[1].Type = HEALTH_DEVICE_MOTOR;
    h.Device[1].Health.State = HEALTH_STARTING;
    Sys_Event_Observe_Health(h);
    h.Device[1].Health.State = HEALTH_OK;
    h.Safe_To_Run = 1;
    Sys_Event_Observe_Health(h);
    assert(!Sys_Event_Get_Stats().Pending);
    h.Device[0].Health = {HEALTH_OFFLINE, HEALTH_REASON_STALE, 120};
    Sys_Event_Observe_Health(h);
    h.Device[0].Health.Reason |= HEALTH_REASON_RECOVERING;
    Sys_Event_Observe_Health(h);
    assert(!Sys_Blackbox_Is_Protected() && Sys_Event_Get_Stats().Pending == 1);
    h.Device[0].Health = {HEALTH_OK, 0, 0};
    Sys_Event_Observe_Health(h);
    Flush_Storage();
    Command("event last", "OFFLINE -> OK");
    Expect("Role         Optional");
    Expect("Cleared      Feedback Timeout");
    h.Device[0] = h.Device[1];
    h.Device_Count = 1;
    h.Device[0].Health = {HEALTH_OFFLINE, HEALTH_REASON_STALE, 101};
    h.Updated_At_us = Now = 12345678;
    h.Safe_To_Run = 0;
    for (unsigned i = 0; i < 100; ++i)
        Sys_Event_Observe_Health(h);
    assert(Sys_Event_Get_Stats().Pending == 2);
    Flush_Storage();
    Command("event fault", "DM");
    Expect("Device       DM Motor");
    Expect("ID           0x21");
    Expect("OK -> OFFLINE");
    Expect("Reason       Feedback Timeout");
    Expect("Mask         0x00000002");
    Expect("Snapshot     -");
    Expect("12.345678");
    Command("event last", "HEALTH_STOP");
    h.Device[0].Health = {HEALTH_OK, 0, 0};
    h.Safe_To_Run = 1;
    h.Updated_At_us = Now += 50000;
    Sys_Event_Observe_Health(h);
    Flush_Storage();
    Command("event last", "HEALTH_ALLOWED");
    assert(SYS_Event.Record(101, 42) && Device_Record(102, 43));
    Flush_Storage();
    Command("event last", "User code    102");
    Expect("Argument     43");
    Command("event list", "[queued] event list");
    Command("event list 2", "[ERR]");
    Complete("event list");
    Expect("Run #1   /   Page 1   /   Count 6");
    Expect("│     - │ USER           │ code=101 arg=42");
    Expect("OK -> OFFLINE (STALE)");
    Command("event list 2", "[queued]");
    Complete("event list");
    Expect("Page 2   /   Count 2");
    Expect("Vision");
    Command("event list 3", "[queued]");
    Complete("event list");
    Expect("Page 3  |  No matching event");
    assert(SYS_Event.Warn("Motor offline", -3) && SYS_Event.Info("电机恢复"));
    assert(!SYS_Event.Info("") && !SYS_Event.Error("123456789012345678901234567890123"));
    Flush_Storage();
    Command("event last", "Level        INFO");
    Expect("Message      电机恢复");
    Check_Box();
    Command("event list","[queued]");
    Complete("event list");
    Expect("WARN           │ Motor offline  arg=-3");
    Check_Box(1, 4);
    // 事件读取完成时不能覆盖正在键入的下一条命令，也不能逐行重画提示符。
    Command("event list", "[queued]");
    Feed("hea");
    Complete("event list");
    Check_Box(1, 4);
    Expect("CAT_BSP> hea");
    assert(Output.find("CAT_BSP> ") == Output.rfind("CAT_BSP> "));
    Feed("lth\r");
    Expect("SYSTEM HEALTH");
    assert(Sys_Storage_Init());
    Control(10);
    Command("event status", "session=1 saved=10");
    Command("event fault previous", "LAST FAULT");
    Expect("Run          #1");
    Expect("00:00:12.345678");
    Expect("Voltage      24.50 V");
    Expect("Device       DM Motor");
    Command("blackbox status", "active=0");
    Expect("protected=1 hold_error=0");
    Command("blackbox on", "[OK]");
    Control(2);
    assert(!Sys_Recording_Status().Active);
    Command("blackbox start", "[queued]");
    Flush_Storage();
    Command("blackbox status","run=2 bank=B older=1 active=1");
    Check_Box(1, 1);
    Command("event fault previous","DM");
    Command("event list previous 2","[queued]");
    Complete("event list");
    Expect("Vision");
    Control(2);
    assert(SYS_Event.Error("drive", -12));
    Flush_Storage();
    Command("event fault", "Level        ERROR");
    Expect("Message      drive");
    Expect("Argument     -12");
    Command("event clear", "[queued]");
    Complete("event clear");
    Command("event status", "saved=0 remaining=2432");
    Command("event fault previous","DM");
    Command("blackbox status", "frozen=0");
    Expect("pushed=1");
    Command("snapshot trigger motor","[queued]");
    Flush_Storage();
    Now+=1100000;
    Flush_Storage();
    Command("snapshot list","motor");
    Check_Box(1, 5);
    assert(SYS_Event.Warn("123456789012345678901234电机", -12));
    Flush_Storage();
    Command("event list", "[queued]");
    Complete("event list");
    // 末栏只剩一格时，双宽汉字整字移到下一行。前四栏仍须留白。
    Expect("│" + std::string(6, ' ') + "│" + std::string(14, ' ') + "│" + std::string(7, ' ') + "│" + std::string(16, ' ') + "│ 电机  arg=-12");
    Check_Box(1, 4);
    Command("blackbox format","[ERR] invalid");
}

static Struct_BB02_Sample Fetch(unsigned sequence, uint64_t *types = nullptr)
{
    Now+=40000;
    Flush_Storage();
    for (unsigned i=0x30000; i+44<=0x31000; ++i)
    {
        if (memcmp(NOR+i,"BB02",4)) continue;
        uint16_t bytes;
        memcpy(&bytes,NOR+i+4,2);
        Struct_BB02_Block block;
        assert(i+bytes<=0x31000 && BB02_Decode(NOR+i,bytes,&block));
        if (sequence<block.First_Seq || sequence-block.First_Seq>=block.Count) continue;
        if (types) *types = block.Types;
        unsigned offset=i+32;
        for (unsigned n=0;n<block.Count;++n)
        {
            Struct_BB02_Sample sample={};
            uint32_t delta;
            memcpy(&delta,NOR+offset,4);
            sample.Timestamp_us=block.First_us+delta;
            sample.Seq=block.First_Seq+n;
            memcpy(&sample.Channel_Mask,NOR+offset+4,2);
            memcpy(&sample.Flags,NOR+offset+6,2);
            offset+=8;
            for (unsigned j=0;j<16;++j)
            {
                if (!(sample.Channel_Mask & (1U<<j))) continue;
                const unsigned width=BB02_Width((block.Types>>(j*4))&15);
                memcpy(&sample.Raw_Data[j],NOR+offset,width);
                offset+=width;
            }
            if (sample.Seq==sequence) return sample;
        }
    }
    abort();
}

static Struct_Sys_Blackbox_Frame Recorded(unsigned sequence)
{
    auto raw=Fetch(sequence);
    Struct_Sys_Blackbox_Frame frame={};
    frame.Timestamp_us=raw.Timestamp_us;
    frame.Channel_Mask=raw.Channel_Mask;
    frame.Flags=raw.Flags;
    frame.Seq=raw.Seq;
    memcpy(frame.Values,raw.Raw_Data,sizeof(frame.Values));
    return frame;
}

static void Typed()
{
    int8_t a=-1; uint8_t b=255; int16_t c=-523; uint16_t d=65535;
    int32_t e=INT32_MIN; const uint32_t f=UINT32_MAX;
    volatile bool g=true;
    const volatile float h=-0.25f;
    const volatile float *missing = nullptr;
    assert(!SYS_Blackbox.Register(2, missing));
    assert(!SYS_Blackbox.Set_Sample_Rate(333) && SYS_Blackbox.Set_Sample_Rate(500));
    assert(!SYS_Blackbox.Register(2,&a,200));
    assert(!SYS_Blackbox.Register(2,&a,0,"abcdefghijklmnop"));
    assert(SYS_Blackbox.Register(2,&a));
    assert(SYS_Blackbox.Register(3,&b));
    assert(SYS_Blackbox.Register(4,&c,500,"Current","mA"));
    assert(SYS_Blackbox.Register(5,&d));
    assert(SYS_Blackbox.Register(6,&e));
    assert(SYS_Blackbox.Register(7,&f));
    assert(SYS_Blackbox.Register(8,&g,50));
    assert(SYS_Blackbox.Register(15,&h,100));
    assert(!SYS_Blackbox.Set_Sample_Rate(100));
    assert(SYS_Blackbox.Set_Mode(BLACKBOX_MANUAL));
    assert(!SYS_Blackbox.Set_Value(9, 7.0f));
    assert(SYS_Blackbox.Start_Run());
    Flush_Storage();
    assert(!SYS_Blackbox.Set_Sample_Rate(1000));
    assert(!SYS_Blackbox.Register(12,&d));
    Control(21);
    // 直接对照旧版 BB02 中的 4 位类型码，避免同宽有符号和无符号类型对调后仍通过。
    uint64_t types = 0;
    const auto first=Fetch(1, &types);
    assert(types == 0x8888888176543288ULL);
    assert(first.Channel_Mask==0x81fd);
    assert(first.Raw_Data[2]==255 && first.Raw_Data[3]==255 && first.Raw_Data[4]==(uint16_t)c);
    assert(first.Raw_Data[5]==65535 && first.Raw_Data[6]==0x80000000 && first.Raw_Data[7]==UINT32_MAX);
    assert(first.Raw_Data[8]==1 && first.Raw_Data[15]==0xbe800000);
    assert(Fetch(2).Channel_Mask==0xfc && Fetch(6).Channel_Mask==0x80fc && Fetch(11).Channel_Mask==0x81fc);
    assert(!SYS_Blackbox.Set_Mode(BLACKBOX_AUTO));
}

static void Channels()
{
    enum { BB_YAW = 2, BB_CURRENT = 3 };
    static volatile float yaw = 0.25f;
    for (unsigned ch : {0U, 1U, 16U, 258U})
    {
        assert(!SYS_Blackbox.Register(ch, &yaw));
        assert(!SYS_Blackbox.Set_Value(ch, 1.0f));
        assert(!SYS_Blackbox.Unregister(ch));
    }
    assert(!SYS_Blackbox.Register(BB_YAW, nullptr));
    assert(SYS_Blackbox.Register(BB_YAW, &yaw));
    assert(!SYS_Blackbox.Register(BB_YAW, &yaw));
    assert(!SYS_Blackbox.Set_Value(BB_YAW, 9.0f));
    Ticks = 1;
    SYS_Control.Begin();
    assert(SYS_Control.Is_Safe() && Motion && SYS_Control.Get_Cycle_Start_us() == Now);
    const uint64_t start = Now;
    Now += 31;
    assert(SYS_Control.Get_Cycle_Start_us() == start);
    assert(SYS_Blackbox.Set_Value(BB_CURRENT, 0.0f));
    assert(!SYS_Blackbox.Register(BB_CURRENT, &yaw));
    assert(Device_Publish(-1.0f));
    SYS_Control.End();
    Struct_Sys_Profile_Stat stat;
    assert(Sys_Profile_Get_Stat(SYS_PROFILE_SLOT_CONTROL_LOOP, &stat));
    assert(stat.Last_us == 31 && stat.Budget_us == 1000 && stat.Sample_Count == 1);
    Struct_Sys_Blackbox_Frame frame = Recorded(1);
    assert(frame.Timestamp_us == start && frame.Flags == SYS_BLACKBOX_SAFE);
    assert(frame.Channel_Mask == 0x40d && frame.Values[0] == 24.5f && frame.Values[2] == yaw);
    assert(frame.Values[3] == 0 && frame.Values[10] == -1.0f);

    // An asynchronous update on the skipped tick survives until the next sample.
    Safe = false;
    assert(Device_Publish(3.0f));
    assert(SYS_Blackbox.Set_Value(BB_CURRENT, 1.5f));
    Control(1);
    assert(!Motion && !SYS_Control.Is_Safe() && Discards);
    yaw = -0.5f;
    assert(Device_Publish(4.0f));
    Control(1);
    frame = Recorded(2);
    assert(!frame.Flags && frame.Channel_Mask == 0x40c && frame.Values[2] == yaw);
    assert(frame.Values[3] == 1.5f && frame.Values[10] == 4.0f);
    Control(2);
    frame = Recorded(3);
    assert(frame.Channel_Mask == 4 && frame.Values[2] == yaw);
    yaw = NAN;
    assert(Device_Publish(INFINITY));
    Control(2);
    frame = Recorded(4);
    assert(frame.Channel_Mask == 0 && frame.Values[2] == 0 && frame.Values[10] == 0);
    assert(SYS_Blackbox.Unregister(BB_YAW));
    assert(!SYS_Blackbox.Unregister(BB_YAW));
    assert(SYS_Blackbox.Set_Value(BB_YAW, 7.0f));
    Sys_Blackbox_Set_Enabled(false);
    assert(!Device_Publish(1.0f));
    Sys_Blackbox_Set_Enabled(true);
    assert(Device_Publish(8.0f));
    Sys_Blackbox_Set_Frozen(true);
    assert(!Device_Publish(2.0f));
    Sys_Blackbox_Set_Frozen(false);
    Control(2);
    assert(Recorded(5).Channel_Mask == 0);
}

// Start from application code before a CLI instance exists.
static void Control_Services()
{
    assert(!SYS_SysID.Start_PRBS(11.0f, 1, 1.0f));
    assert(!SYS_SysID.Start_PRBS(1.0f, 0, 1.0f));
    assert(!SYS_SysID.Start_Chirp(1.0f, 2.0f, 4.0f, 31.0f));
    assert(SYS_SysID.Start_PRBS(2.0f, 1, 1.0f));
    Control(1);
    assert(SYS_SysID.Is_Running() && SYS_SysID.Get_Out() == 2.0f);
    assert(!SYS_SysID.Start_Chirp(1.0f, 3.0f, 1.0f, 1.0f));
    assert(SYS_SysID.Get_Out() == 2.0f);
    Safe = false;
    Control(1);
    assert(!SYS_SysID.Is_Running() && SYS_SysID.Get_Out() == 0.0f && !Motion);
    assert(!SYS_SysID.Start_PRBS(2.0f, 1, 1.0f));
    assert(Device_Publish(1.0f));
    assert(Sys_Virtual_FAT_Set_Export_Mode(true));
    Safe = true;
    assert(!Device_Publish(2.0f) && !SYS_SysID.Start_PRBS(2.0f, 1, 1.0f));
    Control(2);
    assert(!SYS_Control.Is_Safe() && !Motion);
    assert(Sys_Virtual_FAT_Set_Export_Mode(false));
    assert(!Motion);
    Control(1);
    assert(Motion && SYS_Control.Is_Safe() && !SYS_SysID.Is_Running());
    assert(Recorded(2).Channel_Mask == 0);
    assert(SYS_SysID.Start_Chirp(2.0f, 1.0f, 20.0f, 0.1f, true));
    Control(1);
    const Struct_SysID_Status status = SYS_SysID.Get_Status();
    assert(status.Mode == SYSID_MODE_CHIRP_LOG && status.Running && status.Elapsed_s == 0.0f);
    assert(Recorded(3).Channel_Mask == 2);
    SYS_SysID.Stop();
    assert(!SYS_SysID.Is_Running() && SYS_SysID.Get_Out() == 0.0f);
}

static void Task_Services()
{
    Class_Sys_Period period;
    Now = (uint64_t) (UINT32_MAX - 4U) * 1000U;
    period.Init(50);
    period.Wait();
    assert(osKernelGetTickCount() == 45);
    Now += 10000;
    period.Wait();
    assert(osKernelGetTickCount() == 95);
    Now += 51000;
    period.Wait();
    assert(osKernelGetTickCount() == 196);
    period.Init(1);
    period.Wait();
    assert(osKernelGetTickCount() == 197);

    BSP_W25Q64JV.Online = false;
    assert(!Sys_Storage_Prepare_Board());
    BSP_W25Q64JV.Online = true;
    assert(Sys_Storage_Prepare_Board());
    assert(Sys_Storage_Mount());
    float divider = 0;
    assert(Sys_Param_Get_Count() == 3);
    assert(Sys_Param_Get_By_Name("eric.div_ticks", &divider) && divider == 1.0f);
    assert(!Sys_Storage_Run_Background() && MSC_Polls == 1);
    assert(SYS_Blackbox.Start_Run());
    assert(Sys_Storage_Run_Background() && MSC_Polls == 2);
    Sys_Virtual_FAT_Boot_Export();
    const uint64_t start = Now;
    assert(Sys_Storage_Run_Background() && MSC_Polls == 3);
    assert(Now == start + 1000 && Sys_Virtual_FAT_Is_Ready() && !Motion);
    assert(Sys_Virtual_FAT_Set_Export_Mode(false));
    assert(!Sys_Storage_Run_Background() && MSC_Polls == 4);
}

static void Motors()
{
    Command("help motor", "list [page]");
    Expect("CAT_BSP> ");
    Command("motor list", "No motors in health snapshot");
    Test_Motors = 9;
    const unsigned before = Discards;
    const bool motion = Motion;
    Command("motor list", "Motors 9  /  Page 1/2");
    Check_Box(1, 7);
    Expect("1 │ DJI      │ -     │ 0x201  │ OK       │ on  │      2 │ -");
    Expect("2 │ DJI      │ -     │ 0x202  │ OFFLINE  │ on  │     51 │ STALE (0x2)");
    Expect("STARTING │ on  │      - │ NO_DATA (0x1)");
    assert(Output.find("0x209") == std::string::npos);
    Command("motor list 2", "9 │ DJI      │ -     │ 0x209");
    Expect("Motors 9  /  Page 2/2");
    for (const char *bad : {"motor", "motor start", "motor list 0", "motor list 3",
                            "motor list 65536", "motor list 2 extra"})
        Command(bad, "[ERR]");
    Health_Unavailable = true;
    Command("motor list", "[ERR] health unavailable");
    assert(Discards == before && Motion == motion);
}

static void Health_Profile_IMU()
{
    for (unsigned i = 0; i < 8; ++i)
        Sys_Profile_End((Enum_Sys_Profile_Slot) i, Sys_Profile_Begin() - 20 - i, 10);
    for (const char *cmd : {"health", "profile show"})
    {
        Command(cmd, "Last │      Avg │      Max │   Budget");
        Check_Box(!strcmp(cmd, "health") ? 2U : 1U, 5);
        if (!strcmp(cmd, "health"))
        {
            Expect("State      │ OK");
            Expect("Motion allowed    ABI v6");
            Expect("24.5 V");
            Expect("Devices    │ 3 online");
        }
        for (unsigned i = 0; i < 8; ++i)
        {
            char row[96];
            snprintf(row, sizeof(row), "%-15s │ %8u │ %8u │ %8u │ %8u │ %10u",
                     Sys_Profile_Slot_Name((Enum_Sys_Profile_Slot) i), 20 + i, 20 + i, 20 + i, 10, 1);
            Expect(row);
        }
    }
    Command("profile reset", "[OK]");
    Command("profile show", "USER_2          │        0 │        0 │        0 │        0 │          0");
    Command("imu status", "rad               │             1 │             0 │            -1");
    Check_Box(1, 3);
    Expect("deg               │    57.");
    Command("imu calib", "gyro zero         │             4 │             5 │             6");
    Check_Box(1, 3);
    Expect("accel bias g      │             1 │             2 │             3");
    Expect("mount             │             0 │             1 │             0");
}

static void Param()
{
    Command("param list", "parameters=2");
    Expect("gain=1.25");
    Command("param get gain", "gain=1.25");
    Command("param set gain -2.5e-1", "[OK] gain=-0.25");
    Command("param set eric.div_ticks 12", "[OK]");
    Command("param save", "[queued]");
    Command("param set gain 1", "[ERR]");
    Command("msc on", "[ERR]");
    Complete("param save");
    Rate = 3;
    Gain = 0;
    assert(Sys_Storage_Init() && Rate == 12 && Gain == -0.25f);
    Command("param reset", "[queued]");
    Complete("param reset");
    assert(Rate == 1 && Gain == 1.25f);
    assert(Sys_Param_Load_All() && Rate == 1 && Gain == 1.25f);
    for (const char *s : {"nan", "inf", "2e", "1x", "1e90", "1e-80", "10.1", "--2", ".", "1.2.3"})
        Command(std::string("param set gain ") + s, "[ERR]");
    Command("param set eric.div_ticks 1.5", "[ERR]");
    Command("param get missing", "[ERR]");
    assert(Rate == 1 && Gain == 1.25f);
}

static void SysID_Blackbox()
{
    Command("blackbox off", "[OK]");
    Control(2);
    Command("blackbox status", "enabled=0 frozen=0");
    Expect("pushed=0");
    Command("blackbox on", "[OK]");
    Command("blackbox freeze", "[OK]");
    Control(2);
    Command("blackbox status", "enabled=1 frozen=1");
    Expect("pushed=0");
    Command("blackbox unfreeze", "[OK]");
    Safe = false;
    Command("sysid prbs 1 1 1", "[ERR] unsafe");
    Safe = true;
    for (const char *s : {"prbs 10.01 1 1", "prbs 1 1 30.01", "prbs -1 1 2", "prbs 1 0 2",
                          "prbs 1 65536 2", "prbs 1 1.2 1", "chirp 1 3 1 3", "chirp 1 1 450 2",
                          "chirp 1 1 2 1 foo", "chirp 1 1 2 0", "chirp nan 1 2 3", "prbs 1 1 1\\", "chirp 1 1 2 31"})
        Command(std::string("sysid ") + s, "[ERR]");
    Command("sysid status", "running=0");
    Command("sysid prbs 10 2 30", "[OK]");
    const uint64_t first = Now + 1000;
    Control(4);
    assert(Motion);
    Command("sysid status", "running=1 mode=prbs");
    Command("blackbox status", "pushed=2");
    for (unsigned n=1;n<=2;++n)
    {
        const auto frame = Recorded(n);
        assert(frame.Flags == (SYS_BLACKBOX_SAFE | SYS_BLACKBOX_SYSID_ACTIVE));
        assert(frame.Channel_Mask == (n==1 ? 3 : 2));
        assert(n!=1 || frame.Values[0] == 24.5f);
        assert(frame.Timestamp_us == first + (n-1)*2000);
        assert(frame.Values[1] == (n == 1 ? 10.0f : -10.0f));
    }
    Command("blackbox status","flushed=2");
    Safe = false;
    Control(1);
    assert(!Motion && Discards);
    Safe = true;
    Control(1);
    Command("sysid status", "running=0");
    Expect("out=0");
    Control(1);
    Struct_Sys_Blackbox_Stats before, after;
    Sys_Blackbox_Get_Stats(&before);
    Command("sysid prbs 1 1 .001", "[OK]");
    Control(1);
    Sys_Blackbox_Get_Stats(&after);
    assert(after.Pushed_Count == before.Pushed_Count + 1);
    Control(1);
    Command("sysid status", "running=0");
    Command("sysid chirp 2 10 30 .002", "[OK]");
    Control(2);
    Command("sysid status", "running=1 mode=chirp ");
    Control(1);
    Command("sysid status", "running=0");
    Command("sysid chirp 2 1 100 3 log", "[OK]");
    Control(2);
    Command("sysid status", "running=1 mode=chirp-log");
    Command("sysid stop", "[OK]");
    Control(1);
    assert(SYS_SysID.Get_Out() == 0 && !SYS_SysID.Is_Running());
    Command("blackbox clear", "[queued]");
    Complete("blackbox clear");
    assert(!Sys_Storage_Service());
}

static void Crash_MSC()
{
    Command("crash show", "No crash");
    Sys_Fault_Handle_Exception(0x1234, 0x20001000, 3);
    Sys_Fault_Init();
    Command("crash show", "Crash #1 type=3");
    assert(Sys_Storage_Init() && !Sys_Fault_Has_Pending_Record());
    Command("crash show", "LR=00001234 SP=20001000");
    Expect("addr2line");
    Command("msc on", "[ERR]");
    Command("sysid prbs 1 1 1", "[OK]");
    Safe = false;
    Command("msc on", "[OK]");
    assert(Sys_Virtual_FAT_Is_Ready() && Sys_Virtual_FAT_Stop_Required());
    Safe = true;
    Control(2);
    assert(!Motion);
    Command("msc status", "msc on stop=1");
    for (const char *cmd : {"sysid prbs 1 1 1", "sysid chirp 2 1 20 5", "blackbox clear",
                            "blackbox unfreeze", "param save", "param set gain 2", "crash clear"})
        Command(cmd, "[ERR]");
    Command("msc off", "[OK]");
    assert(!Sys_Virtual_FAT_Is_Ready() && !Sys_Virtual_FAT_Stop_Required());
    Command("sysid status", "running=0");
    Command("msc status", "msc off stop=0");
    Command("crash clear", "[queued]");
    Complete("crash clear");
    assert(!Sys_Storage_Get_Crash_Archive_Count());
    Command("crash show", "No crash");
}

static void Eric_Transport()
{
    Command("eric status", "[OK] eric cdc");
    Command("eric winusb", "[OK]");
    assert(EricTool_USB.Get_Transport() == ERICTOOL_USB_TRANSPORT_WINUSB);
    EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback();
    assert(Win_Packets == 1 && !CDC_Packets);
    Command("eric cdc", "[OK]");
    EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback();
    assert(CDC_Packets == 1 && Win_Packets == 1);
    Output.clear();
    Rate = 3;
    const uint64_t before = Now;
    try { Transport_Task(nullptr); }
    catch (End_Ticks &) { assert(Now - before == 2000); }
    Expect("[OK] eric winusb");
}

static void Input()
{
    Command("help", "sysid");
    Check_Box(1, 1);
    for (const char *cmd : {"help motor", "motor -h", "motor --help", "  help   motor  "})
        Command(cmd, "list [page]");
    Command("help unknown", "Unknown command");
    Command("help motor list", "one or zero arguments");
    Command("   ", "CAT_BSP> ");
    Command("hea", "SYSTEM HEALTH");
    Command("  param   get  gain   ", "gain=1.25");
    Command("h", " * help");
    Expect(" * health");
    assert(Output.find("SYSTEM HEALTH") == std::string::npos);
    for (const char *cmd : {"pa set gain 2", "mo list", "hea ", "bl clear", "ms on"})
        Command(cmd, "Unknown command");
    Command("param --help set gain 2", "set <key>");
    assert(Gain == 1.25f && !USB_MSC_Is_Export_Mode());
    for (const char *cmd : {"health extra", "profile", "param", "param set gain", "imu x",
                            "sysid", "blackbox", "crash clear x", "msc x", "eric cdc y"})
        Command(cmd, "[ERR]");
    Command("health" + std::string(120, ' '), "ABI v6");
    Command("health" + std::string(121, ' '), "[ERR]");
    Command(std::string("param set gain 2") + char(0) + "3", "[ERR]");
    Command("param set gain 2" + std::string(140, ' '), "[ERR]");
    Command("param set gain 2" + std::string(5000, ' ') + "param set gain 3", "[ERR]");
    Feed("param set gain 4" + std::string(500, ' '));
    Feed("param set gain 5\n");
    assert(Gain == 1.25f);
    Command("health", "ABI v6");
    Feed("param set gain ");
    RTT = "6\nimu status\r";
    Pump();
    Expect("IMU / READY");
    assert(Gain == 1.25f);
    Feed("7\r");
    assert(Gain == 7);
    Output.clear();
    RTT = std::string(500, ' ') + "param set gain 3\nprofile show\n";
    Pump();
    Expect("USER_2");
    assert(Gain == 7);
    Command("imu statux\bs", "IMU / READY");
    Command("param list", "parameters=64");
    Expect("test.channel.61=61");
    const std::string expected = Output;
    assert(expected.size() > 2 * USB_BUFFER_SIZE);
    // 异步结果先整页送出，紧随其后的参数列表必须完整返回。
    Command("event list", "[queued]");
    Flush_Storage();
    Output.clear();
    Feed("param list\r");
    Expect("[OK] event list");
    Expect(expected);
    assert(Sys_CLI_Init(nullptr, Read));
    Pump();
    Busy = 2;
    Command("param list", "test.channel.61=61");
    assert(!Busy && Output == expected);
    Busy = 8;
    Output.clear();
    Feed("health\n");
    assert(!Busy && Output.empty());
    Command("health", "ABI v6");
}

int main(int argc, char **argv)
{
    if (argc < 2 || argc != (strcmp(argv[1], "demo_export") == 0 ? 3 : 2))
    {
        fprintf(stderr, "Usage: cli_test demo | demo_export SNAPSHOT.BIN | <test>\n");
        return 1;
    }
    assert(embeddedCliNewDefault() == nullptr);
    Sys_CLI_Process(); // 初始化前不派发，也不输出提示符。
    assert(Output.empty());
    memset(NOR, 0xff, sizeof(NOR));
    SYS_Health.Power_Voltage_V = 24.5f;
    Sys_Profile_Init();
    Sys_Fault_Init();
    EricTool_USB.Init();
    const std::string name = argv[1];
    if (name == "task_services") { Task_Services(); return 0; }
    const Struct_Sys_Param_Desc params[] = {
        {"gain", SYS_PARAM_TYPE_FLOAT, &Gain, 4, -10, 10, nullptr},
        {"eric.div_ticks", SYS_PARAM_TYPE_UINT32, &Rate, 4, 1, 1000, nullptr}};
    assert(Sys_Param_Register(params, 2));
    if (name == "input")
    {
        static uint32_t channels[SYS_PARAM_MAX_COUNT - 2];
        for (unsigned i = 0; i < SYS_PARAM_MAX_COUNT - 2; ++i)
        {
            channels[i] = i;
            const std::string key = "test.channel." + std::to_string(i);
            const Struct_Sys_Param_Desc desc = {key.c_str(), SYS_PARAM_TYPE_UINT32, &channels[i], 4, 0, 100, nullptr};
            assert(Sys_Param_Register(&desc, 1));
        }
    }
    assert(Sys_Storage_Init());
    Current = &Client;
    if (name == "typed") { Typed(); return 0; }
    assert(SYS_Blackbox.Start_Run());
    Flush_Storage();
    if (name == "channels") { Channels(); return 0; }
    if (name == "control_services") { Control_Services(); return 0; }
    assert(Sys_CLI_Init(Write, Read));
    if (name == "demo" || name == "demo_check" || name == "demo_export")
    {
        Prepare_Demo();
        if (name == "demo_export") return Demo_Export(argv[2]);
        Demo(name == "demo");
    }
    else if (name == "motor_list") Motors();
    else if (name == "health_profile_imu") Health_Profile_IMU();
    else if (name == "events") Events();
    else if (name == "param") Param();
    else if (name == "sysid_blackbox") SysID_Blackbox();
    else if (name == "crash_msc") Crash_MSC();
    else if (name == "eric_transport") Eric_Transport();
    else if (name == "input") Input();
    else abort();
}
