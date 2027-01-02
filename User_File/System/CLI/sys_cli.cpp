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

// CDC/RTT 由 CPU 复制，CLI 私有对象按自然边界排列。
#define CLI_D1 __attribute__((section(".ram_d1_data")))

static CLI_D1 uint8_t Rx[256];
static CLI_D1 uint8_t Tx[4608];
static CLI_D1 char Numbers[3][32];
static CLI_D1 union
{
    Struct_Sys_Health Health;
    Struct_Sys_Crash_Record Crash;
} Snapshot;
static CLI_D1 Sys_CLI_Read_Callback Reader;
static CLI_D1 Sys_CLI_Write_Callback Writer;
static CLI_D1 uint32_t Head, Tail;
static CLI_D1 bool Dropping;
static CLI_D1 uint16_t Sent, Used;
static CLI_D1 unsigned Retries;
static CLI_D1 const char *Pending;
static CLI_D1 Struct_Sys_Event_Page Event_Page;
static const char Event_List[] = "event list";
static const char Prompt[] = "CAT_BSP> ";

static void Write_Char(char c)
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

static void Write_Text(const char *text)
{
    while (*text) Write_Char(*text++);
}

// 直接在本轮 TX 缓冲中排版。每条命令及每页异步回复分别占用一轮，避免逐行重绘提示符。
static void Print(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void Print(const char *format, ...)
{
    const size_t room = sizeof(Tx) - Used;
    if (!room) return;
    va_list args;
    va_start(args, format);
    const int size = vsnprintf((char *) Tx + Used, room, format, args);
    va_end(args);
    if (size > 0)
        Used += (size_t) size < room ? (size_t) size : room - 1U;
    Write_Text("\r\n");
}

// 每个表格只保存一组列宽，负数表示数字右对齐。边框、表头、数据和续行共用布局。
// 表格单元格两侧各留一格，外框及缩进合计四格。普通详情仍用两格留白。
struct CLI_Grid
{
    static constexpr unsigned Max_Columns = 8;
    uint8_t Count;
    uint8_t Title_Column;
    int8_t Cell[Max_Columns];

    constexpr bool Valid() const
    {
        if (Count > Max_Columns || Title_Column >= Count) return false;
        unsigned width = 3U; // 行首缩进和第一个竖线
        for (unsigned i = 0; i < Count; ++i)
        {
            const unsigned n = Cell[i] < 0 ? -Cell[i] : Cell[i];
            if (n < 2U) return false;
            width += n + 3U;
        }
        return width <= 78U;
    }
};

static constexpr CLI_Grid Events_Grid    = {5, 0, {-4, -12, -5, 14, 25}};
static constexpr CLI_Grid Snapshots_Grid = {6, 2, {-5, -5, -12, -8, 7, 20}};
static constexpr CLI_Grid Motors_Grid    = {8, 4, {-2, 8, 5, 6, 8, 3, -6, 13}};
static constexpr CLI_Grid Profile_Grid   = {6, 0, {15, -8, -8, -8, -8, -10}};
static constexpr CLI_Grid IMU_Grid       = {4, 0, {17, -13, -13, -13}};
static constexpr CLI_Grid Summary_Grid   = {2, 1, {10, 59}};
static_assert(Events_Grid.Valid() && Snapshots_Grid.Valid() && Motors_Grid.Valid() &&
              Profile_Grid.Valid() && IMU_Grid.Valid() && Summary_Grid.Valid(), "Invalid CLI grid");

class CLI_Box
{
    const unsigned Width;
    const CLI_Grid *Grid = nullptr;

    // 只输出重复的框线单元，固件中无需存放整行横线。
    static void Rule(unsigned length)
    {
        while (length--) Write_Text("─");
    }

    unsigned Columns() const { return Grid ? Grid->Count : 1U; }

    unsigned Cell_Width(unsigned i) const
    {
        if (!Grid) return Width;
        const int n = Grid->Cell[i];
        return (unsigned) (n < 0 ? -n : n);
    }

    void Edge(const char *joint, const char *title = nullptr) const
    {
        for (unsigned i = 0; i < Columns(); ++i)
        {
            if (i) Write_Text(joint);
            const unsigned width = Cell_Width(i) + (Grid ? 2U : 4U);
            if (title && (!Grid || i == Grid->Title_Column))
            {
                const size_t length = strnlen(title, width - 2U);
                const unsigned space = width - 2U - length;
                Rule(space / 2U);
                Write_Char(' ');
                for (unsigned j = 0; j < length; ++j) Write_Char(title[j]);
                Write_Char(' ');
                Rule(space - space / 2U);
            }
            else
                Rule(width);
        }
    }

  public:
    explicit CLI_Box(unsigned width = 70U) : Width(width) {}

    void Open(const char *title, const CLI_Grid *grid = nullptr)
    {
        Grid = grid;
        Write_Text("\r\n  ┌");
        Edge("┬", title);
        Write_Text("┐\r\n");
    }

    void Divider(const char *joint = "┼") const
    {
        Write_Text("  ├");
        Edge(joint);
        Write_Text("┤\r\n");
    }

    void Begin_Columns(const CLI_Grid &grid)
    {
        Grid = &grid;
        Divider("┬");
    }

    void End_Columns()
    {
        Divider("┴");
        Grid = nullptr;
    }

    void Close() const
    {
        Write_Text("  └");
        Edge("┴");
        Write_Text("┘\r\n\r\n");
    }

    void Row(const char *format, ...) const __attribute__((format(printf, 2, 3)))
    {
        char line[144];
        va_list args;
        va_start(args, format);
        const int size = vsnprintf(line, sizeof(line), format, args);
        va_end(args);
        if (size < 0) return;
        if ((size_t) size >= sizeof(line))
        {
            size_t end = sizeof(line) - 4U;
            while (end && ((uint8_t) line[end] & 0xc0U) == 0x80U) --end;
            memcpy(line + end, "...", 4);
        }

        // 每列只存一个字节的行内偏移。长字段逐列续行，制表符不送到终端。
        static_assert(sizeof(line) <= 256U, "CLI row offset exceeds one byte");
        uint8_t offset[CLI_Grid::Max_Columns] = {};
        char *next = line;
        const unsigned count = Columns();
        for (unsigned i = 1; i < count; ++i)
        {
            while (*next && *next != '\t') ++next;
            if (*next) *next++ = '\0';
            offset[i] = (uint8_t) (next - line);
        }
        bool more;
        do
        {
            more = false;
            Write_Text(Grid ? "  │ " : "  │  ");
            for (unsigned i = 0; i < count; ++i)
            {
                if (i) Write_Text(" │ ");
                unsigned left = Cell_Width(i);
                const char *p = line + offset[i];
                // 右对齐仅用于数字及 ASCII 列名，其字节数即显示宽度。
                if (Grid && Grid->Cell[i] < 0)
                {
                    const unsigned n = strlen(p);
                    while (left > n) { Write_Char(' '); --left; }
                }
                while (*p && left)
                {
                    const unsigned cells = (uint8_t) *p >= 0xe3U ? 2U : 1U;
                    if (cells > left) break;
                    left -= cells;
                    do { Write_Char(*p++); } while (((uint8_t) *p & 0xc0U) == 0x80U);
                }
                offset[i] = (uint8_t) (p - line);
                while (left--) Write_Char(' ');
                more |= *p != '\0';
            }
            Write_Text(Grid ? " │\r\n" : "  │\r\n");
        } while (more);
    }
};

static const char *Number(float value, unsigned index = 0)
{
    Sys_Param_Format_Number(Numbers[index], sizeof(Numbers[index]), (double) value);
    return Numbers[index];
}

// 复用数字暂存区，事件列表与详情统一按 0.01 V 显示，不引入浮点 printf。
static const char *Event_Voltage(float voltage)
{
    if (!(voltage >= 0.0f && voltage < 1000.0f)) return Number(voltage);
    const unsigned cv = (unsigned) (voltage * 100.0f + 0.5f);
    snprintf(Numbers[0], sizeof(Numbers[0]), "%u.%02u", cv / 100, cv % 100);
    return Numbers[0];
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
    CLI_Box box;
    box.Open("PROFILE (us)", &Profile_Grid);
    box.Row("Slot\tLast\tAvg\tMax\tBudget\tOverruns");
    box.Divider();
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
        box.Row("%s\t%lu\t%lu\t%lu\t%lu\t%lu", Sys_Profile_Slot_Name(slot),
              (unsigned long) stat.Last_us, (unsigned long) stat.Avg_us, (unsigned long) stat.Max_us,
              (unsigned long) stat.Budget_us, (unsigned long) stat.Overrun_Count);
    }
    box.Close();
}

static const char *State(Enum_Sys_Health_State state)
{
    static const char *const names[] = {"DISABLED", "STARTING", "OK", "WARN", "OFFLINE", "FAULT", "UNINIT"};
    return (unsigned) state < sizeof(names) / sizeof(names[0]) ? names[state] : "UNKNOWN";
}

static void Health(char *args)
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
        const bool safe = Sys_Safety_Is_Safe();
        CLI_Box box;
        box.Open("SYSTEM HEALTH", &Summary_Grid);
        box.Row("State\t%-9s  Motion %-8s   ABI v%u",
                State(h.Overall_State), safe ? "allowed" : "blocked", (unsigned) h.ABI_Version);
        box.Row("Board\tIMU %-8s  Flash %-8s  Power %s",
                State(h.IMU.State), State(h.Flash.State), State(h.Power.State));
        box.Row("Voltage\t%s V", Number(h.Power_Voltage_V));
        box.Row("Devices\t%u online   %u offline   %lu total", (unsigned) h.Online_Device_Count,
                (unsigned) h.Offline_Device_Count, (unsigned long) h.Device_Count);
        box.Row("Crash\tpending=%u  boot=%u", (unsigned) h.Crash_Record_Pending, (unsigned) h.Crash_Boot_Count);
        box.Close();
        Show_Profile(h.Profile);
    }
}

static void Profile(char *args)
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

static void Param(char *args)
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
        // 参数列表直接写入剩余发送区，预留提示符和格式化结尾。
        if (Used + sizeof(Prompt) < sizeof(Tx))
            Used += Sys_Param_Format_All((char *) Tx + Used, sizeof(Tx) - Used - sizeof(Prompt));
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

static void Triple(const CLI_Box &box, const char *label, float x, float y, float z)
{
    box.Row("%s\t%s\t%s\t%s", label, Number(x), Number(y, 1), Number(z, 2));
}

static void IMU(char *args)
{
    CLI_Box box;
    if (Is(args, "status", 1))
    {
        const Struct_BMI088_Euler_Telemetry &e = BSP_BMI088.Get_Euler_Telemetry();
        const uint32_t mask = SYS_Enter_Critical();
        const float yaw = e.Yaw_rad, pitch = e.Pitch_rad, roll = e.Roll_rad;
        SYS_Exit_Critical(mask);
        constexpr float deg = 57.2957795f;
        box.Open(BSP_BMI088.Is_Initialized() ? "IMU / READY" : "IMU / NOT READY", &IMU_Grid);
        box.Row("Unit\tYaw\tPitch\tRoll");
        box.Divider();
        Triple(box, "rad", yaw, pitch, roll);
        Triple(box, "deg", yaw * deg, pitch * deg, roll * deg);
        box.Close();
    }
    else if (Is(args, "calib", 1))
    {
        const Struct_BMI088_Calibration c = BSP_BMI088.Get_Calibration();
        const Class_Matrix_f32<3, 3> mount = BSP_BMI088.Get_Mount_Rotation();
        box.Open("IMU CALIBRATION", &IMU_Grid);
        box.Row("Axis\tX\tY\tZ");
        box.Divider();
        Triple(box, "accel bias g", c.Accel_Bias_G[0], c.Accel_Bias_G[1], c.Accel_Bias_G[2]);
        Triple(box, "gyro zero", c.Gyro_Zero_Offset[0], c.Gyro_Zero_Offset[1], c.Gyro_Zero_Offset[2]);
        for (unsigned i = 0; i < 3; ++i)
        {
            Triple(box, "mount", mount[i][0], mount[i][1], mount[i][2]);
        }
        box.Close();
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

static void SysID(char *args)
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

static void Blackbox(char *args)
{
    if (Is(args, "status", 1))
    {
        Struct_Sys_Blackbox_Stats stats;
        Sys_Blackbox_Get_Stats(&stats);
        const Struct_Recording_Status r = Sys_Recording_Status();
        CLI_Box box;
        box.Open("BLACKBOX", &Summary_Grid);
        box.Row("Session\trun=%lu bank=%s older=%lu active=%u mode=%s",
            (unsigned long) r.Run_Id, !r.Run_Id ? "-" : r.Bank ? "B" : "A", (unsigned long) r.Previous_Id,
            r.Active, r.Manual ? "manual" : "auto");
        box.Row("Capture\tenabled=%u frozen=%u protected=%u hold_error=%u error=%u",
              (unsigned) stats.Enabled, (unsigned) stats.Frozen, (unsigned) stats.Protected,
              (unsigned) stats.Hold_Error, r.Error);
        box.Row("Samples\tpushed=%lu flushed=%lu dropped=%lu",
            (unsigned long) stats.Pushed_Count, (unsigned long) stats.Flushed_Count, (unsigned long) stats.Dropped_Count);
        box.Row("Storage\thigh=%lu bytes=%lu", (unsigned long) stats.Ring_High_Water, (unsigned long) stats.TSDB_Used_Bytes);
        box.Row("Snapshot\tsnapshot_busy=%u rejected=%lu", r.Snapshot_Busy, (unsigned long) r.Snapshot_Dropped);
        box.Close();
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

static void Snapshots(char *args)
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
    CLI_Box box;
    Struct_Snapshot_Info entry;
    for (unsigned i = 0; i < 8; ++i)
    {
        if (!Sys_Snapshot_Get((page - 1U) * 8 + i, &entry))
        {
            if (!i) { Print("No matching snapshot"); return; }
            break;
        }
        if (!i)
        {
            box.Open("SNAPSHOTS", &Snapshots_Grid);
            box.Row("ID\tRun\tTime (s)\tBytes\tWindow\tTrigger");
            box.Divider();
        }
        box.Row("%lu\t%lu\t%lu.%06lu\t%lu\t%s\t%s",
                (unsigned long) entry.Id, (unsigned long) entry.Run_Id, (unsigned long) (entry.Trigger_us / 1000000U),
                (unsigned long) (entry.Trigger_us % 1000000U), (unsigned long) entry.Bytes,
                entry.Partial ? "partial" : "full", entry.Reason);
    }
    box.Close();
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

// 一页只取一次健康快照。只读已注册电机，既不切换使能，也不主动发 CAN 帧。
static void Motor(char *args)
{
    uint16_t page = 1;
    if (!Is(args, "list", 1) &&
        !(Is(args, "list", 2) && Parse_Positive_U16(embeddedCliGetToken(args, 2), page)))
    {
        Invalid();
        return;
    }

    Struct_Sys_Health &h = Snapshot.Health;
    if (!Sys_Health_GetSnapshot(&h) || h.Device_Count > SYS_HEALTH_MAX_DEVICES)
    {
        Print("[ERR] health unavailable");
        return;
    }

    CLI_Box box;
    constexpr unsigned page_size = 8;
    const unsigned first = (page - 1U) * page_size;
    unsigned total = 0;
    for (uint32_t i = 0; i < h.Device_Count; ++i)
    {
        const Struct_Sys_Health_Device &d = h.Device[i];
        if (d.Type != HEALTH_DEVICE_MOTOR)
            continue;
        const unsigned index = total++;
        if (index < first || index >= first + page_size)
            continue;
        char age[16] = "-";
        if (d.Health.Data_Age_ms != UINT32_MAX)
            snprintf(age, sizeof(age), "%lu", (unsigned long) d.Health.Data_Age_ms);
        if (index == first)
        {
            box.Open("MOTORS", &Motors_Grid);
            box.Row("#\tDriver\tBus\tID\tState\tEn\tAge ms\tReason");
            box.Divider();
        }
        char reason[32] = "-";
        if (d.Health.Reason)
            snprintf(reason, sizeof(reason), "%s (0x%lx)", Event_Reason(d.Health.Reason), (unsigned long) d.Health.Reason);
        box.Row("%u\t%.16s\t%s\t0x%lx\t%s\t%s\t%s\t%s",
                index + 1U, d.Name ? d.Name : "-", Sys_Event_Bus_Name(d.Bus), (unsigned long) d.Id,
                State(d.Health.State), d.Enabled ? "on" : "off", age, reason);
    }
    if (!total)
        Print("No motors in health snapshot");
    else if (first >= total)
        Print("[ERR] motor page out of range");
    else
    {
        box.End_Columns();
        box.Row("Motors %u  /  Page %u/%u", total, (unsigned) page, (total + page_size - 1U) / page_size);
        box.Close();
    }
}

static const char *Level(uint8_t kind)
{
    return kind == SYS_EVENT_INFO ? "INFO" : kind == SYS_EVENT_WARN ? "WARN" : "ERROR";
}

static const char *Permission(const Struct_Sys_Event &item)
{
    return item.Current ? "HEALTH_ALLOWED" : "HEALTH_STOP";
}

// 列表和详情都用事件内的历史状态，不读取当前设备反馈。
static void Event_Row(const CLI_Box &box, const Struct_Sys_Event &item)
{
    const char *source = "USER";
    const char *voltage = "-";
    char label[33], message[72];
    int32_t argument;
    if (Sys_Event_Read_Text(item, label, &argument))
    {
        source = Level(item.Kind);
        if (item.Previous)
            snprintf(message, sizeof(message), "%s  arg=%ld", label, (long) argument);
        else
            strcpy(message, label);
    }
    else if (item.Kind == SYS_EVENT_USER)
        snprintf(message, sizeof(message), "code=%lu arg=%lu", (unsigned long) item.Code, (unsigned long) item.Argument);
    else
    {
        voltage = Event_Voltage(item.Voltage_V);
        if (item.Kind == SYS_EVENT_PERMISSION)
        {
            source = "SYSTEM";
            strcpy(message, Permission(item));
        }
        else
        {
            source = item.Name;
            if (item.Kind != SYS_EVENT_BOARD)
            {
                const bool bus = item.Bus[0] && strcmp(item.Bus, "-") != 0;
                snprintf(label, sizeof(label), "%.11s %.7s%s0x%lx", item.Name, bus ? item.Bus : "",
                         bus ? " " : "", (unsigned long) item.Id);
                source = label;
            }
            snprintf(message, sizeof(message), "%s -> %s (%s%s)%s", State((Enum_Sys_Health_State) item.Previous),
                     State((Enum_Sys_Health_State) item.Current), item.Current == HEALTH_OK ? "was " : "",
                     Event_Reason(item.Code), item.Kind == SYS_EVENT_OPTIONAL ? " optional" : "");
        }
    }
    box.Row("%lu\t%lu.%06lu\t%s\t%s\t%s", (unsigned long) item.Sequence,
            (unsigned long) (item.Timestamp_us / 1000000ULL), (unsigned long) (item.Timestamp_us % 1000000ULL),
            voltage, source, message);
    if (item.Kind >= SYS_EVENT_BOARD && item.Kind <= SYS_EVENT_OPTIONAL && (item.Code & (item.Code - 1U)))
        box.Row("\t\t\t\tmask=0x%08lx", (unsigned long) item.Code);
}

static void Event_Detail(const Struct_Sys_Event &item, bool fault)
{
    CLI_Box box(32);
    box.Open(fault ? "LAST FAULT" : "LAST EVENT");
    box.Row(" ");
    box.Row("Run          #%lu", (unsigned long) item.Session);
    box.Row("Event        #%lu", (unsigned long) item.Sequence);
    const unsigned long seconds = item.Timestamp_us / 1000000ULL;
    const unsigned long micros = item.Timestamp_us % 1000000ULL;
    const bool ms = micros % 1000 == 0;
    box.Row("Time         %02lu:%02lu:%02lu.%0*lu", seconds / 3600, seconds / 60 % 60,
            seconds % 60, ms ? 3 : 6, ms ? micros / 1000 : micros);
    char text[33];
    int32_t argument;
    if (Sys_Event_Read_Text(item, text, &argument))
    {
        box.Row("Level        %s", Level(item.Kind));
        box.Row("Message      %s", text);
        if (item.Previous) box.Row("Argument     %ld", (long) argument);
    }
    else if (item.Kind == SYS_EVENT_USER)
    {
        box.Row("User code    %lu", (unsigned long) item.Code);
        box.Row("Argument     %lu", (unsigned long) item.Argument);
    }
    else
    {
        if (item.Kind == SYS_EVENT_PERMISSION)
            box.Row("System       %s", Permission(item));
        else
        {
            box.Row("Device       %s%s", item.Name, item.Type == HEALTH_DEVICE_MOTOR ? " Motor" : "");
            if (item.Kind != SYS_EVENT_BOARD)
            {
                box.Row("Bus          %s", item.Bus[0] ? item.Bus : "-");
                box.Row("ID           0x%lx", (unsigned long) item.Id);
                if (item.Kind == SYS_EVENT_OPTIONAL) box.Row("Role         Optional");
            }
            box.Row("State        %s -> %s", State((Enum_Sys_Health_State) item.Previous),
                    State((Enum_Sys_Health_State) item.Current));
            box.Row("%-13s%s", item.Current == HEALTH_OK ? "Cleared" : "Reason",
                    item.Code == HEALTH_REASON_STALE ? "Feedback Timeout" : Event_Reason(item.Code));
            box.Row("Mask         0x%08lx", (unsigned long) item.Code);
        }
        box.Row("Voltage      %s V", Event_Voltage(item.Voltage_V));

        Struct_Snapshot_Info snap;
        if (Sys_Snapshot_Find_Health(item.Session, item.Timestamp_us, &snap))
            box.Row("Snapshot     #%lu%s", (unsigned long) snap.Id, snap.Partial ? " (partial)" : "");
        else
            box.Row("Snapshot     -");
    }
    box.Row(" ");
    box.Close();
}

static void Event(char *args)
{
    const unsigned count = embeddedCliGetTokenCount(args);
    if (!count) { Invalid(); return; }
    const char *target = count>1 ? embeddedCliGetToken(args,2) : "";
    const Enum_Event_View view = !strcmp(target,"previous") ? SYS_EVENT_PREVIOUS :
                                 !strcmp(target,"startup") ? SYS_EVENT_STARTUP : SYS_EVENT_LATEST;
    const unsigned keys = view == SYS_EVENT_LATEST ? 1U : 2U;
    const Struct_Sys_Event_Stats stats = Sys_Event_Get_Stats(view);
    if (Is(args,"status",keys))
    {
        CLI_Box box;
        box.Open("EVENT STORAGE", &Summary_Grid);
        box.Row("Session\tready=%u session=%lu saved=%lu remaining=%lu", (unsigned) stats.Ready,
                (unsigned long) stats.Session, (unsigned long) stats.Saved, (unsigned long) stats.Remaining);
        box.Row("Queue\tpending=%lu dropped=%lu invalid=%lu", (unsigned long) stats.Pending,
                (unsigned long) stats.Dropped, (unsigned long) stats.Invalid);
        box.Close();
    }
    else if (!stats.Ready) Print("[ERR] event storage unavailable");
    else if (Is(args,"clear",1)) Submit(SYS_STORAGE_CLEAR_EVENTS,"event clear");
    else if (Is(args,"last",keys) || Is(args,"fault",keys))
    {
        Struct_Sys_Event item;
        if (Sys_Event_Get_Last(&item, Is(args, "fault", keys), view))
        {
            Event_Detail(item, Is(args, "fault", keys));
        }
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

static void Crash(char *args)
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
            Write_Char(c.Text[i]);
        }
    }
    else
    {
        Invalid();
    }
}

static void MSC(char *args)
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

static void Eric(char *args)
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

struct CLI_Command
{
    const char *name;
    const char *help;
    void (*handler)(char *args);
};

static void Show_Help(char *args);

// 命令名、帮助文本与处理函数只保存一份，同时供 help 和派发查询。
static const CLI_Command Commands[] = {
    {"help", "[command]", Show_Help},
    {"health", "ABI v6 + timing", Health},
    {"motor", "list [page] (read-only health snapshot)", Motor},
    {"profile", "show | reset", Profile},
    {"param", "list | get <key> | set <key> <val> | save | reset", Param},
    {"imu", "status | calib", IMU},
    {"sysid", "status | stop | prbs A div s | chirp A f0 f1 s [log]", SysID},
    {"blackbox", "status | start | on | off | freeze | unfreeze | clear", Blackbox},
    {"snapshot", "list [page] | trigger [reason]", Snapshots},
    {"event", "status|last|fault|list [previous|startup] [page] | clear", Event},
    {"crash", "show | clear", Crash},
    {"msc", "status | on | off (stop mode)", MSC},
    {"eric", "status | cdc | winusb", Eric}
};
static constexpr unsigned Command_Count = sizeof(Commands) / sizeof(Commands[0]);

// CDC1 与 RTT 独立组行，避免两端半行拼成有效命令。只把完整、未截断的行交给解析器。
struct Struct_CLI_Input
{
    char Data[126 + 2]; // 原位分词需要双零结尾
    uint16_t Size;
    bool Invalid;
};
static CLI_D1 Struct_CLI_Input CDC_Input, RTT_Input;
static CLI_D1 bool RTT_First, Initial_Prompt;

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
    Writer = custom_writer;
    Reader = reader ? reader : Read_RTT;
    CDC_Input = {};
    RTT_Input = {};
    Head = Tail = Sent = Used = Retries = 0;
    Dropping = RTT_First = false;
    Pending = nullptr;
    Initial_Prompt = true;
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

// 只有整行仅含一个单词时才允许唯一前缀补全。带参数的命令必须完整匹配。
static const CLI_Command *Find_Command(const char *word, bool complete)
{
    const size_t length = strlen(word);
    const CLI_Command *match = nullptr;
    for (unsigned i = 0; i < Command_Count; ++i)
    {
        const CLI_Command &cmd = Commands[i];
        if (strcmp(word, cmd.name) == 0)
            return &cmd;
        if (complete && strncmp(word, cmd.name, length) == 0)
        {
            if (match)
                return nullptr;
            match = &cmd;
        }
    }
    return match;
}

static void Unknown(const char *word)
{
    Print("Unknown command: \"%s\". Write \"help\" for a list of available commands", word);
}

static void Show_Help(char *args)
{
    const unsigned count = embeddedCliGetTokenCount(args);
    if (count == 0)
    {
        CLI_Box box;
        box.Open("CAT_BSP  /  COMMANDS", &Summary_Grid);
        for (unsigned i = 0; i < Command_Count; ++i)
            box.Row("%s\t%s", Commands[i].name, Commands[i].help);
        box.Close();
        return;
    }
    if (count != 1)
    {
        Print("Command \"help\" receives one or zero arguments");
        return;
    }
    const CLI_Command *cmd = Find_Command(args, false);
    if (cmd)
        Print(" * %s\r\n    %s", cmd->name, cmd->help);
    else
        Unknown(args);
}

static void Dispatch(Struct_CLI_Input &input)
{
    input.Data[input.Size] = '\0';
    embeddedCliTokenizeArgs(input.Data);
    const char *word = input.Data;
    if (!*word)
    {
        Write_Text("\r\n");
        return;
    }

    const size_t length = strlen(word);
    const CLI_Command *cmd = Find_Command(word, length == input.Size);
    if (cmd && length == input.Size)
        Write_Text(cmd->name + length);
    Write_Text("\r\n");

    // 无参数时沿用空指针约定，分词器只在最后一个词后面预留了两个零。
    char *args = input.Data + length + 1U;
    if (!*args) args = nullptr;
    if (!cmd)
    {
        // 多个命令有相同前缀时只列候选，不执行任意一个。
        bool listed = false;
        if (length == input.Size)
        {
            for (unsigned i = 0; i < Command_Count; ++i)
            {
                if (strncmp(word, Commands[i].name, length) != 0) continue;
                Print(" * %s", Commands[i].name);
                listed = true;
            }
        }
        if (!listed) Unknown(word);
    }
    else if (args && (!strcmp(args, "-h") || !strcmp(args, "--help")))
        Print("    %s", cmd->help);
    else
        cmd->handler(args);
}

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
            Write_Text("\r\n[ERR] RX overflow\r\n");
            Write_Text(Prompt);
            return true;
        }
        if (c == '\r' || c == '\n')
        {
            if (input.Invalid)
            {
                input = {};
                Write_Text("\r\n[ERR] invalid or too long line\r\n");
                Write_Text(Prompt);
                return true;
            }
            if (!input.Size)
            {
                continue;
            }
            Dispatch(input);
            Write_Text(Prompt);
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
                Write_Char('\b');
                Write_Char(' ');
                Write_Char('\b');
            }
        }
        // 命令语法不使用引号或转义，拒绝解析器会静默删除的尾随字符。
        else if (c < 32 || c > 126 || c == '"' || c == '\\' || input.Size == sizeof(input.Data) - 2U)
        {
            input.Invalid = true;
        }
        else
        {
            input.Data[input.Size++] = (char) c;
            Write_Char((char) c);
        }
    }
    return false;
}

void Sys_CLI_Process(void)
{
    if (!Reader)
    {
        return;
    }
    if (Sent < Used)
    {
        Flush(false);
        return;
    }
    if (Initial_Prompt)
    {
        Write_Text(Prompt);
        Initial_Prompt = false;
    }
    bool success;
    if (Pending && Sys_Storage_Poll(&success))
    {
        // 异步结果只重画一次提示符。保留正在键入的半行。
        const Struct_CLI_Input &input = CDC_Input.Size ? CDC_Input : RTT_Input;
        Write_Text(input.Size ? "\r\n" : "\r");
        if (success && Pending == Event_List && Event_Page.Count)
        {
            Print("[OK] event list");
            CLI_Box box;
            box.Open("EVENT LOG");
            box.Row("Run #%lu   /   Page %lu   /   Count %lu   /   Newest first",
                    (unsigned long) Event_Page.Items[0].Session, (unsigned long) Event_Page.Number,
                    (unsigned long) Event_Page.Count);
            box.Begin_Columns(Events_Grid);
            box.Row("#\tTime (s)\t  V  \tSource\tEvent");
            box.Divider();
            for (uint32_t i = 0U; i < Event_Page.Count; ++i)
                Event_Row(box, Event_Page.Items[i]);
            box.Close();
        }
        else if (success && Pending == Event_List)
            Print("[OK] event list  |  Page %lu  |  No matching event", (unsigned long) Event_Page.Number);
        else
            Print("[%s] %s", success ? "OK" : "ERR", Pending);
        Pending = nullptr;
        Write_Text(Prompt);
        for (unsigned i = 0; i < input.Size; ++i)
            Write_Char(input.Data[i]);
        Flush(true);
        return;
    }
    // 每轮最多派发一条命令，交替优先级，避免持续输入饿死另一端。
    if (!Consume(RTT_First ? RTT_Input : CDC_Input, RTT_First))
    {
        Consume(RTT_First ? CDC_Input : RTT_Input, !RTT_First);
    }
    RTT_First = !RTT_First;
    Flush(true);
}
