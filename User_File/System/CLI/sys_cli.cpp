/**
 * @file    sys_cli.cpp
 * @author  zzm
 * @brief   TransportTask 内的静态命令行
 */

#include "sys_cli.h"
#include "bsp_bmi088.h"
#include "embedded_cli.h"
#include "erictool.h"
#include "sys_blackbox.h"
#include "sys_critical.h"
#include "sys_event.h"
#include "sys_health.h"
#include "sys_identification.h"
#include "sys_param.h"
#include "sys_safety.h"
#include "sys_storage.h"
#if defined(__ARM_ARCH_7EM__)
#include "SEGGER_RTT.h"
#endif
#include <float.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define CLI_D1 __attribute__((section(".ram_d1_data"), aligned(32)))

static CLI_D1 CLI_UINT CLI_Buffer[BYTES_TO_CLI_UINTS(1536)];
static CLI_D1 uint8_t Rx[256];
static CLI_D1 uint8_t Tx[4608];
static CLI_D1 char Line[192], Numbers[3][32];
static CLI_D1 union
{
    Struct_Sys_Health Health;
    Struct_Sys_Crash_Record Crash;
    char Params[4096];
} Snapshot;
static CLI_D1 EmbeddedCli *CLI;
static CLI_D1 Sys_CLI_Read_Callback Reader;
static CLI_D1 Sys_CLI_Write_Callback Writer;
static CLI_D1 uint32_t Head, Tail;
static CLI_D1 bool Dropping;
static CLI_D1 uint16_t Sent, Used;
static CLI_D1 unsigned Retries;
static CLI_D1 const char *Pending;
static CLI_D1 Struct_Sys_Event_Page Event_Page;
static const char Event_List[] = "event list";

static void Write_Char(EmbeddedCli *, char c)
{
    if (Used < sizeof(Tx))
    {
        Tx[Used++] = (uint8_t) c;
    }
}

// 每轮至多尝试一次 USB 发送，BUSY 留到下一拍。RTT0 配置为 NO_BLOCK_SKIP。
static void Flush(bool mirror)
{
#if defined(__ARM_ARCH_7EM__)
    if (mirror && !Writer && Used)
    {
        SEGGER_RTT_Write(0, Tx, Used);
    }
#else
    (void) mirror;
#endif
    while (Sent < Used)
    {
        const uint16_t size = Used - Sent > USB_BUFFER_SIZE ? USB_BUFFER_SIZE : Used - Sent;
        if (Writer)
        {
            Writer(Tx + Sent, size);
            Sent += size;
            continue;
        }
        const uint8_t result = USB_CLI_Transmit_Data(Tx + Sent, size);
        if (result == USBD_BUSY && ++Retries < 8U)
        {
            return;
        }
        if (result == USBD_OK)
        {
            Sent += size;
            Retries = 0;
            if (Sent < Used)
            {
                return;
            }
        }
        break;
    }
    Used = Sent = 0;
    Retries = 0;
}

static void Print(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void Print(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    vsnprintf(Line, sizeof(Line), format, args);
    va_end(args);
    embeddedCliPrint(CLI, Line);
}

static const char *Number(float value, unsigned index = 0)
{
    Sys_Param_Format_Number(Numbers[index], sizeof(Numbers[index]), (double) value);
    return Numbers[index];
}

static bool Is(const char *args, const char *word, unsigned count)
{
    return embeddedCliGetTokenCount(args) == count && strcmp(args, word) == 0;
}

static void Invalid()
{
    Print("[ERR] invalid arguments, see help");
}

// 限长十进制输入，避免 newlib 浮点转换分配工作区。
static bool Parse(const char *s, float &value)
{
    if (!s || strlen(s) > 32U)
    {
        return false;
    }
    const bool negative = *s == '-';
    if (negative || *s == '+')
    {
        ++s;
    }
    bool point = false, digit = false;
    double magnitude = 0.0;
    int power = 0;
    while (*s)
    {
        if (*s == '.' && !point)
        {
            point = true;
        }
        else if (*s >= '0' && *s <= '9')
        {
            magnitude = magnitude * 10.0 + (*s - '0');
            digit = true;
            power -= point;
        }
        else
        {
            break;
        }
        ++s;
    }
    if (*s == 'e' || *s == 'E')
    {
        ++s;
        const bool minus = *s == '-';
        if (minus || *s == '+')
        {
            ++s;
        }
        if (*s < '0' || *s > '9')
        {
            return false;
        }
        int exponent = 0;
        while (*s >= '0' && *s <= '9')
        {
            exponent = exponent * 10 + (*s++ - '0');
            if (exponent > 80)
            {
                return false;
            }
        }
        power += minus ? -exponent : exponent;
    }
    if (!digit || *s)
    {
        return false;
    }
    while (power > 0)
    {
        magnitude *= 10.0;
        --power;
    }
    while (power < 0)
    {
        magnitude /= 10.0;
        ++power;
    }
    if (magnitude > (double) FLT_MAX)
    {
        return false;
    }
    value = (float) (negative ? -magnitude : magnitude);
    return magnitude == 0.0 || value != 0.0f;
}

static void Submit(Enum_Sys_Storage_Request request, const char *name, Struct_Sys_Event_Page *page = nullptr)
{
    if (Pending || Sys_Safety_Is_Exporting() || !Sys_Storage_Request(request, page))
    {
        Print("[ERR] storage busy or unavailable");
        return;
    }
    Pending = name;
    Print("[queued] %s", name);
}

static void Show_Profile(const Struct_Sys_Profile_Stat *snapshot = nullptr)
{
    Print("name last/avg/max/budget us overrun");
    for (unsigned i = 0; i < SYS_PROFILE_MAX_SLOTS; ++i)
    {
        const Enum_Sys_Profile_Slot slot = (Enum_Sys_Profile_Slot) i;
        Struct_Sys_Profile_Stat stat;
        if (snapshot)
        {
            stat = snapshot[i];
        }
        else
        {
            Sys_Profile_Get_Stat(slot, &stat);
        }
        Print("%s %lu/%lu/%lu/%lu us %lu", Sys_Profile_Slot_Name(slot),
              (unsigned long) stat.Last_us, (unsigned long) stat.Avg_us, (unsigned long) stat.Max_us,
              (unsigned long) stat.Budget_us, (unsigned long) stat.Overrun_Count);
    }
}

static const char *State(Enum_Sys_Health_State state)
{
    static const char *const names[] = {"disabled", "starting", "ok", "warn", "offline", "fault", "uninit"};
    return (unsigned) state < sizeof(names) / sizeof(names[0]) ? names[state] : "unknown";
}

static void Health(EmbeddedCli *, char *args, void *)
{
    Struct_Sys_Health &h = Snapshot.Health;
    if (embeddedCliGetTokenCount(args))
    {
        Invalid();
    }
    else if (!Sys_Health_GetSnapshot(&h))
    {
        Print("[ERR] health unavailable");
    }
    else
    {
        Print("Health ABI v%u state=%s safe=%u voltage=%s V", (unsigned) h.ABI_Version,
              State(h.Overall_State), (unsigned) Sys_Safety_Is_Safe(), Number(h.Power_Voltage_V));
        Print("IMU=%s Flash=%s Power=%s", State(h.IMU.State), State(h.Flash.State), State(h.Power.State));
        Print("devices online=%u offline=%u total=%lu crash pending=%u boot=%u",
              (unsigned) h.Online_Device_Count, (unsigned) h.Offline_Device_Count, (unsigned long) h.Device_Count,
              (unsigned) h.Crash_Record_Pending, (unsigned) h.Crash_Boot_Count);
        Show_Profile(h.Profile);
    }
}

static void Profile(EmbeddedCli *, char *args, void *)
{
    if (Is(args, "show", 1))
    {
        Show_Profile();
    }
    else if (Is(args, "reset", 1))
    {
        Sys_Profile_Reset_All();
        Print("[OK] profile reset");
    }
    else
    {
        Invalid();
    }
}

static void Param(EmbeddedCli *, char *args, void *)
{
    const char *key = embeddedCliGetToken(args, 2);
    float value;
    if (!Sys_Storage_Is_Ready() || Pending)
    {
        Print("[ERR] storage busy or unavailable");
    }
    else if (Is(args, "list", 1))
    {
        Print("parameters=%u", (unsigned) Sys_Param_Get_Count());
        const size_t size = Sys_Param_Format_All(Snapshot.Params, sizeof(Snapshot.Params));
        for (size_t i = 0; i < size; ++i)
        {
            Write_Char(CLI, Snapshot.Params[i]);
        }
    }
    else if (Is(args, "get", 2) && Sys_Param_Get_By_Name(key, &value))
    {
        Print("%s=%s", key, Number(value));
    }
    else if (Is(args, "set", 3) && !Sys_Safety_Is_Exporting() && Parse(embeddedCliGetToken(args, 3), value) &&
             Sys_Param_Set_By_Name(key, value))
    {
        Print("[OK] %s=%s", key, Number(value));
    }
    else if (Is(args, "save", 1))
    {
        Submit(SYS_STORAGE_SAVE_PARAMS, "param save");
    }
    else if (Is(args, "reset", 1))
    {
        Submit(SYS_STORAGE_RESET_PARAMS, "param reset");
    }
    else
    {
        Print("[ERR] check numeric key, value and export mode");
    }
}

static void Triple(const char *label, float x, float y, float z)
{
    Print("%s %s %s %s", label, Number(x), Number(y, 1), Number(z, 2));
}

static void IMU(EmbeddedCli *, char *args, void *)
{
    if (Is(args, "status", 1))
    {
        const Struct_BMI088_Euler_Telemetry &e = BSP_BMI088.Get_Euler_Telemetry();
        const uint32_t mask = SYS_Enter_Critical();
        const float yaw = e.Yaw_rad, pitch = e.Pitch_rad, roll = e.Roll_rad;
        SYS_Exit_Critical(mask);
        constexpr float deg = 57.2957795f;
        Print("initialized=%u yaw pitch roll", (unsigned) BSP_BMI088.Is_Initialized());
        Triple("rad", yaw, pitch, roll);
        Triple("deg", yaw * deg, pitch * deg, roll * deg);
    }
    else if (Is(args, "calib", 1))
    {
        const Struct_BMI088_Calibration c = BSP_BMI088.Get_Calibration();
        const Class_Matrix_f32<3, 3> mount = BSP_BMI088.Get_Mount_Rotation();
        Triple("accel bias g", c.Accel_Bias_G[0], c.Accel_Bias_G[1], c.Accel_Bias_G[2]);
        Triple("gyro zero", c.Gyro_Zero_Offset[0], c.Gyro_Zero_Offset[1], c.Gyro_Zero_Offset[2]);
        for (unsigned i = 0; i < 3; ++i)
        {
            Triple("mount", mount[i][0], mount[i][1], mount[i][2]);
        }
    }
    else
    {
        Invalid();
    }
}

static bool Parse_Positive_U16(const char *text, uint16_t &value)
{
    uint32_t n = 0;
    while (*text >= '0' && *text <= '9')
    {
        n = 10U * n + (unsigned) (*text++ - '0');
        if (n > UINT16_MAX)
        {
            return false;
        }
    }
    value = (uint16_t) n;
    return n && !*text;
}

static void SysID(EmbeddedCli *, char *args, void *)
{
    if (Is(args, "status", 1))
    {
        const Struct_SysID_Status status = SYS_SysID.Get_Status();
        const char *name = status.Mode == SYSID_MODE_PRBS ? "prbs" :
                           status.Mode == SYSID_MODE_CHIRP_LOG ? "chirp-log" :
                           status.Mode == SYSID_MODE_CHIRP_LINEAR ? "chirp" : "none";
        Print("sysid running=%u mode=%s elapsed=%s s out=%s", (unsigned) status.Running, name,
              Number(status.Elapsed_s), Number(status.Out, 1));
        return;
    }
    if (Is(args, "stop", 1))
    {
        SYS_SysID.Stop();
        Print("[OK] sysid stopped");
        return;
    }

    const bool prbs = Is(args, "prbs", 4);
    const bool logarithmic = Is(args, "chirp", 6) && strcmp(embeddedCliGetToken(args, 6), "log") == 0;
    float amp, duration, start, end;
    uint16_t divider;
    if ((!prbs && !logarithmic && !Is(args, "chirp", 5)) ||
        !Parse(embeddedCliGetToken(args, 2), amp) ||
        !Parse(embeddedCliGetToken(args, prbs ? 4 : 5), duration))
    {
        Invalid();
        return;
    }
    const bool started = prbs ?
        Parse_Positive_U16(embeddedCliGetToken(args, 3), divider) && SYS_SysID.Start_PRBS(amp, divider, duration) :
        Parse(embeddedCliGetToken(args, 3), start) && Parse(embeddedCliGetToken(args, 4), end) &&
        SYS_SysID.Start_Chirp(amp, start, end, duration, logarithmic);
    if (started)
    {
        Print("[OK] sysid started");
    }
    else if (!Sys_Safety_Is_Safe())
    {
        Print("[ERR] unsafe or MSC export");
    }
    else
    {
        Invalid();
    }
}

static void Blackbox(EmbeddedCli *, char *args, void *)
{
    if (Is(args, "status", 1))
    {
        Struct_Sys_Blackbox_Stats stats;
        Sys_Blackbox_Get_Stats(&stats);
        Print("blackbox enabled=%u frozen=%u pushed=%lu flushed=%lu dropped=%lu high=%lu bytes=%lu protected=%u hold_error=%u",
              (unsigned) stats.Enabled, (unsigned) stats.Frozen, (unsigned long) stats.Pushed_Count,
              (unsigned long) stats.Flushed_Count, (unsigned long) stats.Dropped_Count,
              (unsigned long) stats.Ring_High_Water, (unsigned long) stats.TSDB_Used_Bytes,
              (unsigned) stats.Protected, (unsigned) stats.Hold_Error);
        const auto r = Sys_Recording_Status();
        Print("run=%lu bank=%s older=%lu active=%u mode=%s error=%u snapshot_busy=%u rejected=%lu",
              (unsigned long)r.Run_Id, !r.Run_Id ? "-" : r.Bank ? "B" : "A", (unsigned long)r.Previous_Id,
              r.Active, r.Manual ? "manual" : "auto", r.Error, r.Snapshot_Busy,
              (unsigned long)r.Snapshot_Dropped);
    }
    else if (Sys_Safety_Is_Exporting() || Pending || !Sys_Storage_Is_Ready())
    {
        Print("[ERR] storage busy or unavailable");
    }
    else if (Is(args, "start", 1))
    {
        if (Sys_Recording_Status().Active) Print("[OK] already active");
        else Print(SYS_Blackbox.Start_Run() ? "[queued] blackbox start" : "[ERR] start rejected");
    }
    else if (Is(args, "clear", 1))
    {
        Submit(SYS_STORAGE_CLEAR_BLACKBOX, "blackbox clear");
    }
    else if (Is(args, "unfreeze", 1) && Sys_Blackbox_Is_Protected())
    {
        Submit(SYS_STORAGE_RELEASE_BLACKBOX, "blackbox unfreeze");
    }
    else
    {
        if (Is(args, "on", 1) || Is(args, "off", 1))
        {
            Sys_Blackbox_Set_Enabled(Is(args, "on", 1));
        }
        else if (Is(args, "freeze", 1) || Is(args, "unfreeze", 1))
        {
            Sys_Blackbox_Set_Frozen(Is(args, "freeze", 1));
        }
        else
        {
            Invalid();
            return;
        }
        Print("[OK] blackbox %s", args);
    }
}

static void Snapshots(EmbeddedCli *, char *args, void *)
{
    if (Is(args, "trigger", 1) || Is(args, "trigger", 2))
    {
        const char *reason = Is(args,"trigger",1) ? "MANUAL" : embeddedCliGetToken(args,2);
        Print(Sys_Blackbox_Trigger(reason) ? "[queued] snapshot trigger" : "[ERR] snapshot unavailable");
        return;
    }
    if (!Is(args,"list",1) && !Is(args,"list",2))
    {
        Invalid();
        return;
    }
    uint16_t page = 1;
    if (Is(args,"list",2) && !Parse_Positive_U16(embeddedCliGetToken(args,2), page))
    {
        Invalid();
        return;
    }
    Struct_Snapshot_Info entry;
    for (unsigned i=0; i<8; ++i)
    {
        if (!Sys_Snapshot_Get((page-1U)*8+i, &entry))
        {
            if (!i) Print("No matching snapshot");
            break;
        }
        Print("snapshot #%lu run=%lu t=%lu.%06lu bytes=%lu partial=%u %s",
              (unsigned long)entry.Id, (unsigned long)entry.Run_Id, (unsigned long)(entry.Trigger_us/1000000U),
              (unsigned long)(entry.Trigger_us%1000000U), (unsigned long)entry.Bytes, entry.Partial, entry.Reason);
    }
}

static const char *Event_Reason(uint32_t reason)
{
    static const char *const labels[] = {
        "NO_DATA", "STALE", "SPI", "RECOVERY", "SAMPLE_LOSS", "INVALID_SAMPLE", "TIMESTAMP",
        "FILTER_RESET", "RECOVERING", "ADC", "UNDERVOLTAGE", "DEVICE_FAULT", "INIT_FAILED"};
    for (unsigned i = 0; i < sizeof(labels) / sizeof(labels[0]); ++i)
    {
        if (reason & (1U << i))
        {
            return labels[i];
        }
    }
    return "-";
}

static void Print_Event(const Struct_Sys_Event &item)
{
    const unsigned long session = item.Session, sequence = item.Sequence;
    const unsigned long seconds = item.Timestamp_us / 1000000ULL;
    const unsigned long micros = item.Timestamp_us % 1000000ULL;
    char text[33];
    int32_t argument;
    if (Sys_Event_Read_Text(item,text,&argument))
    {
        const char *level = item.Kind == SYS_EVENT_INFO ? "INFO" : item.Kind == SYS_EVENT_WARN ? "WARN" : "ERROR";
        if (item.Previous)
            Print("#%lu session=%lu t=%lu.%06lu %s %s arg=%ld", sequence, session, seconds, micros,
                  level, text, (long)argument);
        else Print("#%lu session=%lu t=%lu.%06lu %s %s", sequence, session, seconds, micros, level, text);
    }
    else if (item.Kind == SYS_EVENT_USER)
    {
        Print("#%lu session=%lu t=%lu.%06lu USER code=%lu arg=%lu", sequence, session, seconds, micros,
              (unsigned long) item.Code, (unsigned long) item.Argument);
    }
    else if (item.Kind == SYS_EVENT_PERMISSION)
    {
        Print("#%lu session=%lu t=%lu.%06lu SYSTEM %s V=%s", sequence, session, seconds, micros,
              item.Current ? "HEALTH_ALLOWED" : "HEALTH_STOP", Number(item.Voltage_V));
    }
    else
    {
        Print("#%lu session=%lu t=%lu.%06lu %s %s id=0x%lx type=%u %s%s->%s %s 0x%08lx V=%s",
              sequence, session, seconds, micros, item.Name, item.Bus, (unsigned long) item.Id,
              (unsigned) item.Type, item.Kind == SYS_EVENT_OPTIONAL ? "optional " : "",
              State((Enum_Sys_Health_State) item.Previous), State((Enum_Sys_Health_State) item.Current),
              Event_Reason(item.Code), (unsigned long) item.Code, Number(item.Voltage_V));
    }
}

static void Event(EmbeddedCli *, char *args, void *)
{
    const unsigned count = embeddedCliGetTokenCount(args);
    if (!count) { Invalid(); return; }
    const char *target = count>1 ? embeddedCliGetToken(args,2) : "";
    const Enum_Event_View view = !strcmp(target,"previous") ? SYS_EVENT_PREVIOUS :
                                 !strcmp(target,"startup") ? SYS_EVENT_STARTUP : SYS_EVENT_LATEST;
    const unsigned keys = view == SYS_EVENT_LATEST ? 1U : 2U;
    const auto stats = Sys_Event_Get_Stats(view);
    if (Is(args,"status",keys))
    {
        Print("event ready=%u session=%lu saved=%lu remaining=%lu pending=%lu dropped=%lu invalid=%lu",
              (unsigned)stats.Ready, (unsigned long)stats.Session, (unsigned long)stats.Saved,
              (unsigned long)stats.Remaining, (unsigned long)stats.Pending, (unsigned long)stats.Dropped,
              (unsigned long)stats.Invalid);
    }
    else if (!stats.Ready) Print("[ERR] event storage unavailable");
    else if (Is(args,"clear",1)) Submit(SYS_STORAGE_CLEAR_EVENTS,"event clear");
    else if (Is(args,"last",keys) || Is(args,"fault",keys))
    {
        Struct_Sys_Event item;
        if (Sys_Event_Get_Last(&item,Is(args,"fault",keys),view)) Print_Event(item);
        else Print("No matching event");
    }
    else if (Is(args,"list",keys) || Is(args,"list",keys+1))
    {
        uint16_t page = 1;
        if (Pending) Print("[ERR] storage busy");
        else if (count>keys && !Parse_Positive_U16(embeddedCliGetToken(args,keys+1),page)) Invalid();
        else
        {
            Event_Page.Number=page;
            Event_Page.View=view;
            Submit(SYS_STORAGE_READ_EVENTS,Event_List,&Event_Page);
        }
    }
    else Invalid();
}

static void Crash(EmbeddedCli *, char *args, void *)
{
    if (Is(args, "clear", 1))
    {
        Submit(SYS_STORAGE_CLEAR_CRASH, "crash clear");
    }
    else if (Is(args, "show", 1))
    {
        Struct_Sys_Crash_Record &c = Snapshot.Crash;
        if (!Sys_Fault_Read_Pending(&c) && !Sys_Storage_Read_Latest_Crash(&c))
        {
            Print(Sys_Storage_Get_Crash_Archive_Count() ? "[ERR] storage busy" : "No crash recorded");
            return;
        }
        Print("Crash #%lu type=%lu task=%.32s LR=%08lx SP=%08lx", (unsigned long) c.Sequence,
              (unsigned long) c.Fault_Type, c.Task_Name, (unsigned long) c.Fault_LR, (unsigned long) c.Fault_SP);
        Print("CFSR=%08lx HFSR=%08lx BFAR=%08lx MMFAR=%08lx", (unsigned long) c.CFSR,
              (unsigned long) c.HFSR, (unsigned long) c.BFAR, (unsigned long) c.MMFAR);
        for (unsigned i = 0; i < c.Text_Length && i < sizeof(c.Text); ++i)
        {
            Write_Char(CLI, c.Text[i]);
        }
    }
    else
    {
        Invalid();
    }
}

static void MSC(EmbeddedCli *, char *args, void *)
{
#ifdef H7_USB_USE_CHERRYUSB
    if (Is(args, "status", 1))
    {
        Print("msc %s stop=%u", USB_MSC_Is_Export_Mode() ? "on" : "off", (unsigned) Sys_Safety_Is_Exporting());
    }
    else if (Is(args, "on", 1) || Is(args, "off", 1))
    {
        if (Pending || !USB_MSC_Set_Export_Mode(Is(args, "on", 1)))
        {
            Print("[ERR] stop motion first or check storage");
            return;
        }
        if (Sys_Safety_Is_Exporting())
        {
            SYS_SysID.Stop();
        }
        Print("[OK] msc %s", args);
    }
    else
    {
        Invalid();
    }
#else
    (void) args;
    Print("[ERR] MSC unavailable on ST CDC");
#endif
}

static void Eric(EmbeddedCli *, char *args, void *)
{
    if (Is(args, "cdc", 1))
    {
        EricTool_USB.Set_Transport(ERICTOOL_USB_TRANSPORT_CDC0);
    }
#ifdef H7_USB_USE_CHERRYUSB
    else if (Is(args, "winusb", 1))
    {
        EricTool_USB.Set_Transport(ERICTOOL_USB_TRANSPORT_WINUSB);
    }
#endif
    else if (!Is(args, "status", 1))
    {
        Invalid();
        return;
    }
    Print("[OK] eric %s", EricTool_USB.Get_Transport() == ERICTOOL_USB_TRANSPORT_CDC0 ? "cdc" : "winusb");
}

static const CliCommandBinding Commands[] = {
    {"health", "ABI v6 and WCET", true, nullptr, Health},
    {"profile", "show | reset", true, nullptr, Profile},
    {"param", "list | get <key> | set <key> <val> | save | reset", true, nullptr, Param},
    {"imu", "status | calib", true, nullptr, IMU},
    {"sysid", "status | stop | prbs <amp> <div_ticks> <dur_s> | chirp <amp> <f0_hz> <f1_hz> <dur_s> [log]",
     true, nullptr, SysID},
    {"blackbox", "status | start | on | off | freeze | unfreeze | clear", true, nullptr, Blackbox},
    {"snapshot", "list [page] | trigger [reason]", true, nullptr, Snapshots},
    {"event", "status|last|fault|list [previous|startup] [page] | clear", true, nullptr, Event},
    {"crash", "show | clear", true, nullptr, Crash},
    {"msc", "status | on | off (stop mode)", true, nullptr, MSC},
    {"eric", "status | cdc | winusb", true, nullptr, Eric}
};

// CDC1 与 RTT 独立组行，避免两端半行拼成有效命令。只把完整、未截断的行交给解析器。
struct Struct_CLI_Input
{
    char Data[126];
    uint16_t Size;
    bool Invalid;
};
static CLI_D1 Struct_CLI_Input CDC_Input, RTT_Input;
static CLI_D1 bool RTT_First;

static int Read_RTT()
{
#if defined(__ARM_ARCH_7EM__)
    return SEGGER_RTT_HasKey() ? SEGGER_RTT_GetKey() : -1;
#else
    return -1;
#endif
}

bool Sys_CLI_Init(Sys_CLI_Write_Callback custom_writer, Sys_CLI_Read_Callback reader)
{
    EmbeddedCliConfig config = {};
    config.invitation = "> ";
    config.rxBufferSize = 128;
    config.cmdBufferSize = 128;
    config.maxBindingCount = sizeof(Commands) / sizeof(Commands[0]);
    config.cliBuffer = CLI_Buffer;
    config.cliBufferSize = sizeof(CLI_Buffer);
    CLI = embeddedCliNew(&config);
    if (!CLI)
    {
        return false;
    }
    for (unsigned i = 0; i < config.maxBindingCount; ++i)
    {
        if (!embeddedCliAddBinding(CLI, Commands[i]))
        {
            CLI = nullptr;
            return false;
        }
    }
    Writer = custom_writer;
    Reader = reader ? reader : Read_RTT;
    CLI->writeChar = Write_Char;
    CDC_Input = {};
    RTT_Input = {};
    Head = Tail = Sent = Used = Retries = 0;
    Dropping = RTT_First = false;
    Pending = nullptr;
    return true;
}

// 单生产者预留最后一个槽发布丢行标记。即使消费者在溢出途中赶上，也不接受残余后缀。
static constexpr uint8_t Lost_Line = 0xffU;
void Sys_CLI_Feed_Rx_ISR(const uint8_t *data, uint16_t length)
{
    for (unsigned i = 0; data && i < length; ++i)
    {
        const uint8_t c = data[i];
        if (!Dropping)
        {
            const uint32_t head = __atomic_load_n(&Head, __ATOMIC_RELAXED);
            const uint32_t depth = head - __atomic_load_n(&Tail, __ATOMIC_ACQUIRE);
            Dropping = depth >= sizeof(Rx) - 1U;
            if (depth < sizeof(Rx))
            {
                Rx[head % sizeof(Rx)] = Dropping ? Lost_Line : (c == Lost_Line ? 0U : c);
                __atomic_store_n(&Head, head + 1U, __ATOMIC_RELEASE);
            }
        }
        if (c == '\r' || c == '\n')
        {
            Dropping = false;
        }
    }
}

void Sys_CLI_Feed_Rx(const uint8_t *data, uint16_t length)
{
    Sys_CLI_Feed_Rx_ISR(data, length);
}

static int Read_CDC()
{
    const uint32_t tail = __atomic_load_n(&Tail, __ATOMIC_RELAXED);
    if (tail == __atomic_load_n(&Head, __ATOMIC_ACQUIRE))
    {
        return -1;
    }
    const int c = Rx[tail % sizeof(Rx)];
    __atomic_store_n(&Tail, tail + 1U, __ATOMIC_RELEASE);
    return c;
}

static void Ignore_Echo(EmbeddedCli *, char) {}

static bool Consume(Struct_CLI_Input &input, bool rtt)
{
    for (unsigned i = 0; i < 64U; ++i)
    {
        const int c = rtt ? Reader() : Read_CDC();
        if (c < 0)
        {
            break;
        }
        if (!rtt && c == Lost_Line)
        {
            input = {};
            Print("[ERR] RX overflow");
            return true;
        }
        if (c == '\r' || c == '\n')
        {
            if (input.Invalid)
            {
                input = {};
                Print("[ERR] invalid or too long line");
                return true;
            }
            if (!input.Size)
            {
                continue;
            }
            // 组行时已实时回显。库只负责解析和命令输出。
            CLI->writeChar = Ignore_Echo;
            for (unsigned j = 0; j < input.Size; ++j)
            {
                embeddedCliReceiveChar(CLI, input.Data[j]);
            }
            embeddedCliProcess(CLI);
            CLI->writeChar = Write_Char;
            embeddedCliReceiveChar(CLI, '\r');
            embeddedCliProcess(CLI);
            input.Size = 0;
            return true;
        }
        if (input.Invalid)
        {
            continue;
        }
        if (c == '\b' || c == 127)
        {
            if (input.Size)
            {
                --input.Size;
                Write_Char(CLI, '\b');
                Write_Char(CLI, ' ');
                Write_Char(CLI, '\b');
            }
        }
        // 命令语法不使用引号或转义，拒绝解析器会静默删除的尾随字符。
        else if (c < 32 || c > 126 || c == '"' || c == '\\' || input.Size == sizeof(input.Data))
        {
            input.Invalid = true;
        }
        else
        {
            input.Data[input.Size++] = (char) c;
            Write_Char(CLI, (char) c);
        }
    }
    return false;
}

void Sys_CLI_Process(void)
{
    if (!CLI)
    {
        return;
    }
    if (Sent < Used)
    {
        Flush(false);
        return;
    }
    embeddedCliProcess(CLI);
    bool success;
    if (Pending && Sys_Storage_Poll(&success))
    {
        Print("[%s] %s", success ? "OK" : "ERR", Pending);
        if (success && Pending == Event_List)
        {
            Print("page=%lu count=%lu", (unsigned long) Event_Page.Number, (unsigned long) Event_Page.Count);
            for (uint32_t i = 0U; i < Event_Page.Count; ++i)
            {
                Print_Event(Event_Page.Items[i]);
            }
        }
        Pending = nullptr;
    }
    // 每轮最多派发一条命令，交替优先级，避免持续输入饿死另一端。
    if (!Consume(RTT_First ? RTT_Input : CDC_Input, RTT_First))
    {
        Consume(RTT_First ? CDC_Input : RTT_Input, !RTT_First);
    }
    RTT_First = !RTT_First;
    Flush(true);
}
