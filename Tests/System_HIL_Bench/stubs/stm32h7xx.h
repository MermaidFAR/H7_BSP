#ifndef HIL_STM32H7XX_H
#define HIL_STM32H7XX_H

#include <stdint.h>
#include "cmsis_compiler.h"

#ifdef __cplusplus
extern "C" {
#endif
uint32_t Hil_Get_Interrupt_Mask(void);
void Hil_Set_Interrupt_Mask(uint32_t mask);
#ifdef __cplusplus
}
#endif

// 单线程调度下保留中断嵌套语义，并用编译器屏障约束健康快照的发布顺序。
#define __get_PRIMASK() Hil_Get_Interrupt_Mask()
#define __set_PRIMASK(mask) Hil_Set_Interrupt_Mask(mask)
#define __disable_irq() Hil_Set_Interrupt_Mask(1U)
#define __DMB() __atomic_thread_fence(__ATOMIC_SEQ_CST)
#define POSITION_VAL(mask) ((uint32_t) __builtin_ctz(mask))
#define CLEAR_BIT(reg, bit) ((reg) &= ~(bit))
#endif
