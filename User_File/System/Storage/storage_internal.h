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
bool Blackbox_Anchor_Locked(uint64_t timestamp_us);

#endif /* STORAGE_INTERNAL_H */
