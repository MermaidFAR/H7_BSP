/**
 * @file    sys_recording.h
 * @author  zzm
 * @brief   黑匣子运行边界、故障快照与诊断状态接口（请求由 Storage_Task 执行）
 */

#ifndef SYS_RECORDING_H
#define SYS_RECORDING_H

#include <stdint.h>

enum Enum_Blackbox_Mode
{
    BLACKBOX_AUTO,
    BLACKBOX_MANUAL
};

/** @brief BB02 通道类型码。数值写入运行目录和波形块，须与历史日志一致。 */
enum Enum_BB02_Type : uint8_t
{
    BB02_TYPE_NONE = 0,
    BB02_TYPE_BOOL = 1,
    BB02_TYPE_INT8 = 2,
    BB02_TYPE_UINT8 = 3,
    BB02_TYPE_INT16 = 4,
    BB02_TYPE_UINT16 = 5,
    BB02_TYPE_INT32 = 6,
    BB02_TYPE_UINT32 = 7,
    BB02_TYPE_FLOAT32 = 8
};

/** @brief Run_Id 是最近的有效运行编号，非零时 Bank=0/1 对应 A/B。
 *  @note Active 表示本次启动已建立运行。采样还要求 Enabled、未冻结且未处于导出模式。
 */
struct Struct_Recording_Status
{
    uint32_t Run_Id, Bank, Previous_Id;
    bool Active, Manual, Error, Snapshot_Busy;
    uint32_t Snapshot_Dropped;
};

/** @brief Trigger_us 从触发所在那次上电起计时。Bytes 是已提交的 BB02 载荷字节数。 */
struct Struct_Snapshot_Info
{
    uint64_t Trigger_us;
    uint32_t Id, Run_Id, Bytes;
    bool Partial;
    char Reason[33];
};

/** @brief 只允许在待机且没有启动请求时切换模式。 */
bool Sys_Blackbox_Set_Mode(Enum_Blackbox_Mode mode);
/** @brief 异步申请启动，已启动时重复调用不会切区。用 Active 确认运行已建立。 */
bool Sys_Blackbox_Start_Run();
bool Sys_Blackbox_Trigger(const char *reason);
bool Sys_Blackbox_Set_Window(uint32_t before_ms, uint32_t after_ms);
Struct_Recording_Status Sys_Recording_Status();
/** @brief index 从 0 开始，由新到旧读取。仅有触发头、缺少提交标记时 Partial=true、Bytes=0。 */
bool Sys_Snapshot_Get(uint32_t index, Struct_Snapshot_Info *out);
/** @brief 按非零运行编号和微秒时刻精确查找 HEALTH_STOP 快照。命中后仍须检查 Partial 和 Bytes。
 *  @note 同一轮健康检查中可能有多个设备同时异常，匹配结果不能唯一确定故障源。
 */
bool Sys_Snapshot_Find_Health(uint32_t run_id, uint64_t trigger_us, Struct_Snapshot_Info *out);

#endif /* SYS_RECORDING_H */
