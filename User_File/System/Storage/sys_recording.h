/**
 * @file    sys_recording.h
 * @author  zzm
 * @brief   黑匣子运行边界、故障快照与诊断状态接口（请求由 Storage_Task 执行）
 */

#ifndef SYS_RECORDING_H
#define SYS_RECORDING_H

#include <stdint.h>

/** @brief 黑匣子启动模式：AUTO 在主电源稳态 250 ms 后自动开始，MANUAL 由业务显式开始。 */
enum Enum_Blackbox_Mode
{
    BLACKBOX_AUTO,
    BLACKBOX_MANUAL
};

/** @brief 当前运行目录、A/B 区归属与快照状态摘要。 */
struct Struct_Recording_Status
{
    uint32_t Run_Id, Bank, Previous_Id;
    bool Active, Manual, Error, Snapshot_Busy;
    uint32_t Snapshot_Dropped;
};

/** @brief 独立故障快照元数据（Partial 为真表示窗口不足、缺帧或写入中断）。 */
struct Struct_Snapshot_Info
{
    uint64_t Trigger_us;
    uint32_t Id, Run_Id, Bytes;
    bool Partial;
    char Reason[33];
};

/** @brief 设置自动/手动启动模式，仅在未启动且无待开始请求时允许切换。 */
bool Sys_Blackbox_Set_Mode(Enum_Blackbox_Mode mode);

/** @brief 请求启动本次上电的新一轮记录（同次上电最多推进一轮，由 Storage_Task 执行）。 */
bool Sys_Blackbox_Start_Run();

/** @brief 请求按当前窗口保存独立故障快照（reason 最长 32 B 可打印字符，触发间隔至少 1 s）。 */
bool Sys_Blackbox_Trigger(const char *reason);

/** @brief 设置快照前后窗口（ms，各不超过 10000，总和 1～12000，快照空闲时生效）。 */
bool Sys_Blackbox_Set_Window(uint32_t before_ms, uint32_t after_ms);

/** @brief 原子读取当前运行边界与快照状态。 */
Struct_Recording_Status Sys_Recording_Status();

/** @brief 按最新到最旧索引读取快照信息；掉电中断、缺少提交标记的条目仅保留触发信息（Partial=true、Bytes=0）。 */
bool Sys_Snapshot_Get(uint32_t index, Struct_Snapshot_Info *out);

#endif /* SYS_RECORDING_H */
