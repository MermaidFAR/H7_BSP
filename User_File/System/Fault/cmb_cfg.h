/**
 * @file    cmb_cfg.h
 * @author  zzm
 * @brief   STM32H723 与 FreeRTOS 的 CmBacktrace 配置
 */

#ifndef CMB_CFG_H
#define CMB_CFG_H

#include "sys_fault.h"

#define CMB_CPU_PLATFORM_TYPE CMB_CPU_ARM_CORTEX_M7
#define CMB_USING_OS_PLATFORM
#define CMB_OS_PLATFORM_TYPE CMB_OS_PLATFORM_FREERTOS
#define CMB_PRINT_LANGUAGE CMB_PRINT_LANGUAGE_ENGLISH
#define CMB_CALL_STACK_MAX_DEPTH 16
#define CMB_USING_DUMP_STACK_INFO
#define CMB_DUMP_STACK_DEPTH_SIZE 8
#define CMB_CODE_SECTION_START _stext
#define CMB_CODE_SECTION_END _etext
#define CMB_CSTACK_BLOCK_START _sstack
#define CMB_CSTACK_BLOCK_END _estack
#define cmb_println(...) Sys_Fault_Append_Line(__VA_ARGS__)

#endif
