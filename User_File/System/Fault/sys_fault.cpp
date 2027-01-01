/**
 * @file    sys_fault.cpp
 * @author  zzm
 * @brief   RAM_D3 崩溃中继，异常路径不访问外部存储
 */

#include "sys_fault.h"
#include "sys_timestamp.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if defined(__ARM_ARCH_7EM__)
#include "stm32h7xx.h"
extern "C"
{
#include "cm_backtrace.h"
    extern const int _sstack, _estack;
}
static Struct_Sys_Crash_Record Fault_Record __attribute__((section(".noinit_crash"), aligned(32)));
static volatile bool Fault_Ready;
#else
// 主机测试可直接模拟掉电、位翻转和跨启动保留。
Struct_Sys_Crash_Record Fault_Record;
#endif

static_assert(sizeof(Struct_Sys_Crash_Record) == 2648U, "Crash record v1 layout changed");
static_assert(offsetof(Struct_Sys_Crash_Record, Crc32) == 2644U, "Crash record CRC layout changed");
static volatile bool Fault_Pending;
static uint32_t Fault_Sequence;
static const uint32_t Fault_Archived_Magic = 0x41524348U; // ARCH，仅保留累计序号。

uint32_t Sys_Fault_Compute_CRC32(const void *data, size_t length)
{
    const uint8_t *bytes = (const uint8_t *) data;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < length; i++)
    {
        crc ^= bytes[i];
        for (uint32_t bit = 0; bit < 8U; bit++)
        {
            crc = (crc >> 1) ^ ((crc & 1U) != 0U ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

static uint32_t Fault_Record_CRC(void)
{
    return Sys_Fault_Compute_CRC32(&Fault_Record, offsetof(Struct_Sys_Crash_Record, Crc32));
}

static void Fault_Flush(void)
{
#if defined(__ARM_ARCH_7EM__)
    __DSB();
    SCB_CleanDCache_by_Addr((uint32_t *) &Fault_Record, (sizeof(Fault_Record) + 31U) & ~31U);
    __DSB();
#endif
}

static bool Fault_Valid(void)
{
    return (Fault_Record.Magic == SYS_FAULT_MAGIC || Fault_Record.Magic == Fault_Archived_Magic) &&
           Fault_Record.Version == SYS_FAULT_VERSION &&
           Fault_Record.Text_Length < sizeof(Fault_Record.Text) &&
           Fault_Record.Text[Fault_Record.Text_Length] == '\0' &&
           Fault_Record.Task_Name[sizeof(Fault_Record.Task_Name) - 1U] == '\0' &&
           Fault_Record.Crc32 == Fault_Record_CRC();
}

void Sys_Fault_Init(void)
{
    if (!Fault_Valid())
    {
        memset(&Fault_Record, 0, sizeof(Fault_Record));
        Fault_Flush();
    }
    Fault_Sequence = Fault_Record.Sequence;
    Fault_Pending = Fault_Record.Magic == SYS_FAULT_MAGIC;
#if defined(__ARM_ARCH_7EM__)
    cm_backtrace_init("H7_BSP", "DM-MC02", "CAT_BSP");
    Fault_Ready = true;
    // 分别记录可配置异常，避免默认升级为 HardFault。
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    __DSB();
    __ISB();
#endif
}

bool Sys_Fault_Has_Pending_Record(void)
{
    return Fault_Pending;
}

uint8_t Sys_Fault_Get_Boot_Crash_Count(void)
{
    return Fault_Sequence > UINT8_MAX ? UINT8_MAX : (uint8_t) Fault_Sequence;
}

bool Sys_Fault_Read_Pending(Struct_Sys_Crash_Record *out)
{
    if (out == nullptr || !Fault_Pending || !Fault_Valid())
    {
        return false;
    }
    memcpy(out, &Fault_Record, sizeof(*out));
    return true;
}

void Sys_Fault_Clear_Pending(void)
{
    if (!Fault_Pending)
    {
        return;
    }
    Fault_Pending = false;
    memset(&Fault_Record, 0, sizeof(Fault_Record));
    Fault_Record.Magic = Fault_Archived_Magic;
    Fault_Record.Version = SYS_FAULT_VERSION;
    Fault_Record.Sequence = Fault_Sequence;
    Fault_Record.Crc32 = Fault_Record_CRC();
    Fault_Flush();
}

void Sys_Fault_Append_Line(const char *fmt, ...)
{
    const size_t used = Fault_Record.Text_Length;
    const size_t limit = sizeof(Fault_Record.Text) - 1U;
    if (fmt == nullptr || used >= limit || Fault_Pending)
    {
        return;
    }
    va_list args;
    va_start(args, fmt);
    const int written = vsnprintf(Fault_Record.Text + used, limit + 1U - used, fmt, args);
    va_end(args);
    if (written < 0)
    {
        Fault_Record.Text[used] = '\0';
        return;
    }
    size_t end = used + (size_t) written;
    if (end < limit)
    {
        Fault_Record.Text[end++] = '\n';
    }
    else
    {
        end = limit;
    }
    Fault_Record.Text[end] = '\0';
    Fault_Record.Text_Length = (uint16_t) end;
}

#if defined(__ARM_ARCH_7EM__)
/** @brief CmBacktrace 会直接读取异常帧，入栈失败或栈越界时只留寄存器摘要。 */
static bool Fault_Frame_Valid(uint32_t lr, uint32_t sp)
{
    if (!Fault_Ready || (sp & 3U) != 0U ||
        (Fault_Record.CFSR & (SCB_CFSR_STKERR_Msk | SCB_CFSR_MSTKERR_Msk |
                              SCB_CFSR_LSPERR_Msk | SCB_CFSR_MLSPERR_Msk)) != 0U)
    {
        return false;
    }
    const bool task = (lr & 4U) != 0U;
    const uint32_t base = task ? (uint32_t) vTaskStackAddr() : (uint32_t) &_sstack;
    const uint32_t end = task ? base + vTaskStackSize() * sizeof(uint32_t) : (uint32_t) &_estack;
    const uint32_t frame_size = (lr & 16U) != 0U ? 32U : 104U;
    return sp >= base && sp < end && end - sp >= frame_size;
}
#endif

void Sys_Fault_Handle_Exception(uint32_t fault_lr, uint32_t fault_sp, uint32_t fault_type)
{
#if defined(__ARM_ARCH_7EM__)
    __disable_irq();
    if (!Fault_Ready && Fault_Valid())
    {
        Fault_Sequence = Fault_Record.Sequence;
    }
#endif
    Fault_Pending = false;
    memset(&Fault_Record, 0, sizeof(Fault_Record));
    Fault_Record.Magic = SYS_FAULT_MAGIC;
    Fault_Record.Version = SYS_FAULT_VERSION;
    Fault_Record.Sequence = Fault_Sequence + 1U;
    Fault_Record.Fault_Type = fault_type;
    Fault_Record.Fault_LR = fault_lr;
    Fault_Record.Fault_SP = fault_sp;
#if defined(__ARM_ARCH_7EM__)
    Fault_Record.CFSR = SCB->CFSR;
    Fault_Record.HFSR = SCB->HFSR;
    Fault_Record.BFAR = SCB->BFAR;
    Fault_Record.MMFAR = SCB->MMFAR;
    Fault_Record.Timestamp_us = Fault_Ready ? SYS_Timestamp_Get_Microsecond() : 0U;
    const char *name = (fault_lr & 4U) != 0U && Fault_Ready ? vTaskName() : "MSP";
    strncpy(Fault_Record.Task_Name, name, sizeof(Fault_Record.Task_Name) - 1U);
#else
    Fault_Record.Timestamp_us = SYS_Timestamp_Get_Microsecond();
#endif
    // 先写解析提示，确保后续输出截断时仍可查阅。
    Sys_Fault_Append_Line("arm-none-eabi-addr2line -e H7_BSP.elf -afpiC <PCs>");
#if defined(__ARM_ARCH_7EM__)
    if (Fault_Frame_Valid(fault_lr, fault_sp))
    {
        // 若回溯本身触发 HardFault，二次进入时跳过 CmBacktrace 的单次调用断言。
        Fault_Ready = false;
        cm_backtrace_fault(fault_lr, fault_sp);
    }
    else
    {
        Sys_Fault_Append_Line("Backtrace unavailable: invalid frame or early fault");
    }
#endif
    Fault_Record.Crc32 = Fault_Record_CRC();
    Fault_Flush();
#if defined(__ARM_ARCH_7EM__)
    if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U)
    {
        __BKPT(0);
        for (;;)
        {
            __NOP();
        }
    }
    NVIC_SystemReset();
#endif
}
