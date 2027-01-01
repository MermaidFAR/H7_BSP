/**
 * @file    sys_fault.h
 * @author  zzm
 * @brief   跨系统复位的崩溃记录与归档接口
 */

#ifndef SYS_FAULT_H
#define SYS_FAULT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define SYS_FAULT_MAGIC 0x43525348U
#define SYS_FAULT_VERSION 1U

typedef struct Struct_Sys_Crash_Record
{
    uint32_t Magic;
    uint32_t Version;
    uint32_t Sequence;
    uint32_t Fault_Type; ///< 1 HardFault, 2 MemManage, 3 BusFault, 4 UsageFault
    uint64_t Timestamp_us;
    uint32_t Fault_LR;
    uint32_t Fault_SP;
    uint32_t CFSR;
    uint32_t HFSR;
    uint32_t BFAR;
    uint32_t MMFAR;
    char Task_Name[32];
    uint16_t Text_Length;
    char Text[2560];
    uint16_t Reserved;
    uint32_t Crc32;
} Struct_Sys_Crash_Record;

/** @brief 启动时验证保留区，在 TIM5 时基绑定后调用。 */
void Sys_Fault_Init(void);
bool Sys_Fault_Has_Pending_Record(void);
/** @brief 上次启动时读到的累计崩溃序号，饱和至 255。 */
uint8_t Sys_Fault_Get_Boot_Crash_Count(void);
/** @brief 归档任务单消费者接口，成功归档后才可清除。 */
bool Sys_Fault_Read_Pending(Struct_Sys_Crash_Record *out);
void Sys_Fault_Clear_Pending(void);
/** @brief 仅供异常记录过程追加一行文本。 */
void Sys_Fault_Append_Line(const char *fmt, ...);
uint32_t Sys_Fault_Compute_CRC32(const void *data, size_t length);
void Sys_Fault_Handle_Exception(uint32_t fault_lr, uint32_t fault_sp, uint32_t fault_type);

#ifdef __cplusplus
}
#endif
#endif
