/** @file sys_virtual_fat.h @author zzm @brief 只读 FAT16 导出会话。 */
#ifndef SYS_VIRTUAL_FAT_H
#define SYS_VIRTUAL_FAT_H
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 任务调用，等待 StorageTask 完成。禁止在 USB 接收回调中直接调用。 */
bool Sys_Virtual_FAT_Set_Export_Mode(bool enable);
bool Sys_Virtual_FAT_Is_Ready(void);
void Sys_Virtual_FAT_Get_Capacity(uint32_t *block_count, uint16_t *block_size);
/** @brief 读操作仅限持有会话的 StorageTask。 */
bool Sys_Virtual_FAT_Read_Sector(uint32_t lba, uint8_t *buf, uint32_t sector_count);
bool Sys_Virtual_FAT_Write_Sector(uint32_t lba, const uint8_t *buf, uint32_t sector_count);

/** @brief 调度前锁存启动按键，控制任务在整个导出期间保持停机。 */
void Sys_Virtual_FAT_Boot_Export(void);
bool Sys_Virtual_FAT_Stop_Required(void);
void Sys_Virtual_FAT_Service(void);

#ifdef __cplusplus
}
#endif
#endif /* SYS_VIRTUAL_FAT_H */
