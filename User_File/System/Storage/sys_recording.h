/**
 * @file    sys_recording.h
 * @author  zzm
 * @brief   黑匣子运行边界、故障快照与诊断状态接口（请求由 Storage_Task 执行）
 */

#pragma once
#include <stdint.h>

enum Enum_Blackbox_Mode
{
    BLACKBOX_AUTO,
    BLACKBOX_MANUAL
};

/** @brief Run_Id 为最近的有效运行，0 表示尚未开始。Bank=0/1 对应 A/B。 */
struct Struct_Recording_Status
{
    uint32_t Run_Id, Bank, Previous_Id;
    bool Active, Manual, Error, Snapshot_Busy;
    uint32_t Snapshot_Dropped;
};

/** @brief Trigger_us 是故障触发时刻，Bytes 为已提交的 BB02 载荷长度。 */
struct Struct_Snapshot_Info
{
    uint64_t Trigger_us;
    uint32_t Id, Run_Id, Bytes;
    bool Partial;
    char Reason[33];
};

bool Sys_Blackbox_Set_Mode(Enum_Blackbox_Mode mode);
/** @brief 异步受理启动请求。是否已经采集以 Active 为准。 */
bool Sys_Blackbox_Start_Run();
bool Sys_Blackbox_Trigger(const char *reason);
bool Sys_Blackbox_Set_Window(uint32_t before_ms, uint32_t after_ms);
Struct_Recording_Status Sys_Recording_Status();
// 按最新到最旧读取。掉电中断、缺少提交标记的快照仅保留触发信息，Partial=true、Bytes=0。
bool Sys_Snapshot_Get(uint32_t index, Struct_Snapshot_Info *out);
/** @brief 在 RAM 目录中匹配运行编号和触发时刻相同的 HEALTH_STOP 快照。命中后检查 Partial 和 Bytes。 */
bool Sys_Snapshot_Find_Health(uint32_t run_id, uint64_t trigger_us, Struct_Snapshot_Info *out);
