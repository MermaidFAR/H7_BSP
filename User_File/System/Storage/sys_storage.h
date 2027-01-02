/**
 * @file    sys_storage.h
 * @author  zzm
 * @brief   存储任务和外部读取仲裁
 */

#ifndef SYS_STORAGE_H
#define SYS_STORAGE_H

#include "sys_fault.h"

enum Enum_Sys_Storage_Request
{
    SYS_STORAGE_SAVE_PARAMS = 1,
    SYS_STORAGE_RESET_PARAMS,
    SYS_STORAGE_CLEAR_BLACKBOX,
    SYS_STORAGE_CLEAR_CRASH,
    SYS_STORAGE_READ_EVENTS,
    SYS_STORAGE_CLEAR_EVENTS,
    SYS_STORAGE_RELEASE_BLACKBOX,
    SYS_STORAGE_PAUSE_FOR_MSC
};

/** @brief 仅在启动阶段挂载；Service 每次处理一个异步请求，或推进运行边界、事件、波形与快照服务。 */
bool Sys_Storage_Init(void);
bool Sys_Storage_Service(void);

/** @brief 返回仲裁与请求通道是否可用（Init 返回 false 但通道可用时，记录冻结以保留现场供排查或导出）。 */
bool Sys_Storage_Is_Ready(void);

/** @brief 提交异步存储请求，调用方通过 Poll 读取结果，暂停成功后须主动释放。
 *  @note 读取事件时传入页号与结果缓冲，保持有效至 Poll 完成。 */
bool Sys_Storage_Request(Enum_Sys_Storage_Request request, struct Struct_Sys_Event_Page *page = nullptr);
bool Sys_Storage_Poll(bool *success);
bool Sys_Storage_Read_Latest_Crash(Struct_Sys_Crash_Record *out);
uint32_t Sys_Storage_Get_Crash_Archive_Count(void);

/** @brief 申请外部直读权限；仅限任务上下文，须由同一任务获取、读取并释放，禁止嵌套。 */
bool Sys_Storage_Acquire_External_Read(uint32_t timeout_ms);
void Sys_Storage_Release_External_Read(void);
bool Sys_Storage_Read_Partition_Bytes(const char *part_name, uint32_t offset, void *dst, uint32_t length);

/** @brief 单次分区直读，内部自动获取并释放外部读权限。 */
bool Sys_Storage_Read_Raw_Partition(const char *part_name, uint32_t offset, void *dst, uint32_t length);

#endif /* SYS_STORAGE_H */
