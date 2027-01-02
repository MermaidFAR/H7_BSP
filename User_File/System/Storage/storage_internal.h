/**
 * @file    storage_internal.h
 * @author  zzm
 * @brief   仅供存储层使用，Locked 函数要求调用方持有总线
 */

#ifndef STORAGE_INTERNAL_H
#define STORAGE_INTERNAL_H

extern "C"
{
#include "flashdb.h"
}
// FAL 在非调试模式重定义了 assert。
#undef assert

#define STORAGE_D1 __attribute__((section(".ram_d1_data"), aligned(32)))

bool Storage_Flash_Ready(void);
void Storage_Reset_IO(void);
bool Storage_IO_Ok(void);
bool Storage_Try_Lock(void);
void Storage_Unlock(void);

bool Param_Mount_Locked(void);
bool Param_Save_Locked(const char *key);
bool Param_Reset_Locked(void);
bool Blackbox_Mount_Locked(void);
bool Blackbox_Clear_Locked(void);
bool Blackbox_Flush_Locked(void);
uint32_t Storage_Run_Id();
uint32_t Storage_Run_Bank();
bool Storage_Run_Active();
void Recording_Observe_Power(uint64_t now_us, bool powered);
void Event_Disable_Locked();
void Event_Start_Run_Locked();
void Storage_Skip_Blank_Erase(bool enable);
bool Blackbox_Release_Locked(void);

void Event_Mount_Locked(void);
bool Event_Flush_Locked(void);
bool Event_Clear_Locked(void);
bool Event_Read_Page_Locked(struct Struct_Sys_Event_Page *page);
bool Event_Enqueue(const struct Struct_Sys_Event &event);
void Snapshot_Trigger_Health(uint64_t now_us);

#endif /* STORAGE_INTERNAL_H */
