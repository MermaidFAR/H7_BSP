/**
 * @file    sys_event.h
 * @author  zzm
 * @brief   独立于波形采样的故障与应用事件
 */

#ifndef SYS_EVENT_H
#define SYS_EVENT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief 非阻塞复制到待写队列。返回 true 表示已接收，落盘进度由 event status 查询。 */
    bool Sys_Event_Record(uint32_t code, uint32_t argument);

#ifdef __cplusplus
}

/** @brief EV02 事件类别（USER/BOARD/DEVICE/OPTIONAL/PERMISSION 沿用结构化字段，INFO/WARN/ERROR 承载短文本）。 */
enum Enum_Sys_Event_Kind
{
    SYS_EVENT_USER,
    SYS_EVENT_BOARD,
    SYS_EVENT_DEVICE,
    SYS_EVENT_OPTIONAL,
    SYS_EVENT_PERMISSION,
    SYS_EVENT_INFO,
    SYS_EVENT_WARN,
    SYS_EVENT_ERROR
};

class Class_Sys_Event
{
  public:
    /** @brief 非阻塞入队短文本事件（最多 32 个 UTF-8 可打印字节，可附带 int32_t 参数）；超长、空、含控制字符或队列满返回 false。 */
    bool Info(const char *s) { return Text(SYS_EVENT_INFO, s, 0, false); }
    bool Warn(const char *s) { return Text(SYS_EVENT_WARN, s, 0, false); }
    bool Error(const char *s) { return Text(SYS_EVENT_ERROR, s, 0, false); }
    bool Info(const char *s, int32_t arg) { return Text(SYS_EVENT_INFO, s, arg, true); }
    bool Warn(const char *s, int32_t arg) { return Text(SYS_EVENT_WARN, s, arg, true); }
    bool Error(const char *s, int32_t arg) { return Text(SYS_EVENT_ERROR, s, arg, true); }

    /** @brief 非阻塞入队数值型用户事件（兼容原有接口）。 */
    bool Record(uint32_t code, uint32_t argument = 0U) { return Sys_Event_Record(code, argument); }

  private:
    bool Text(uint8_t kind, const char *s, int32_t arg, bool has_arg);
};

extern Class_Sys_Event SYS_Event;

/** @brief EV02 固定 64 B 记录；健康事件的 Code 为原因位、Argument 为数据龄期（ms），文本事件复用偏移 16～51 存放正文与参数。 */
struct Struct_Sys_Event
{
    uint64_t Timestamp_us;
    uint32_t Sequence;
    uint32_t Session;
    uint32_t Id;
    uint32_t Code;
    uint32_t Argument;
    float Voltage_V;
    char Name[12];
    char Bus[8];
    uint8_t Type;
    uint8_t Kind;
    uint8_t Previous;
    uint8_t Current;
    uint32_t Crc32;
    uint32_t Magic;
};
static_assert(sizeof(Struct_Sys_Event) == 64U, "EV02 layout");

struct Struct_Sys_Event_Stats
{
    uint32_t Session;
    uint32_t Saved;
    uint32_t Remaining;
    uint32_t Pending;
    uint32_t Dropped;
    uint32_t Invalid;
    bool Ready;
};

/** @brief 事件查询视图：最近/当前运行、上一有效运行或独立启动区（session=0）。 */
enum Enum_Event_View
{
    SYS_EVENT_LATEST,
    SYS_EVENT_PREVIOUS,
    SYS_EVENT_STARTUP
};

struct Struct_Sys_Event_Page
{
    uint32_t Number; // 从 1 开始，按新到旧读取。
    uint32_t Count;
    Struct_Sys_Event Items[6];
    Enum_Event_View View;
};

/** @brief 读取指定事件视图的容量、有效数、待写与丢弃统计。 */
Struct_Sys_Event_Stats Sys_Event_Get_Stats(Enum_Event_View view = SYS_EVENT_LATEST);

/** @brief 读取已校验的最近一条持久化事件；fault_only 包含设备、板载故障及用户 Error。 */
bool Sys_Event_Get_Last(Struct_Sys_Event *out, bool fault_only = false, Enum_Event_View view = SYS_EVENT_LATEST);

/** @brief 从 INFO/WARN/ERROR 类型记录中解出以 NUL 结尾的文本与可选有符号参数。 */
bool Sys_Event_Read_Text(const Struct_Sys_Event &event, char (&text)[33], int32_t *arg);

/** @brief 仅由 StatusTask 在发布健康快照后调用，单写者读取本次完整快照。 */
void Sys_Event_Observe_Health(const volatile struct Struct_Sys_Health &health);

#endif /* __cplusplus */
#endif /* SYS_EVENT_H */
