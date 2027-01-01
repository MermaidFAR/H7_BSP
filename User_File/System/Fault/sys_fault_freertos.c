/**
 * @file    sys_fault_freertos.c
 * @author  zzm
 * @brief   异常上下文只读 FreeRTOS 任务栈边界
 */

#include "cm_backtrace.h"
#include "task.h"
#include <stddef.h>
#include <string.h>

extern TaskHandle_t volatile pxCurrentTCB;
extern uint8_t _sbss[], _ebss[], _sram_d1_data[], _eram_d1_data[];

/* FreeRTOS 10.3.1 tasks.c 的 pxStack、pcTaskName、pxEndOfStack。
 * 仅按字节偏移复制，避免以 StaticTask_t 别名解引用内核 TCB。 */
_Static_assert(configRECORD_STACK_HIGH_ADDRESS == 1 && portSTACK_GROWTH < 0, "Check task stack bounds");
_Static_assert(sizeof(StackType_t) == 4 && configMAX_TASK_NAME_LEN == 32, "Check FreeRTOS ABI");
_Static_assert(offsetof(StaticTask_t, pxDummy6) == 48, "Check pxStack");
_Static_assert(offsetof(StaticTask_t, ucDummy7) == 52, "Check pcTaskName");
_Static_assert(offsetof(StaticTask_t, pxDummy8) == 84, "Check pxEndOfStack");

/* heap_5 的两个分区与静态任务对象均位于以下链接区间。 */
static bool Fault_In_Task_RAM(uintptr_t start, uintptr_t end)
{
    return start < end && (start & 3U) == 0U &&
           ((start >= (uintptr_t) _sbss && end <= (uintptr_t) _ebss) ||
            (start >= (uintptr_t) _sram_d1_data && end <= (uintptr_t) _eram_d1_data));
}

static const uint8_t *Fault_Current_TCB(void)
{
    const uintptr_t addr = (uintptr_t) pxCurrentTCB;
    return Fault_In_Task_RAM(addr, addr + sizeof(StaticTask_t)) ? (const uint8_t *) addr : NULL;
}

uint32_t *vTaskStackAddr(void)
{
    const uint8_t *tcb = Fault_Current_TCB();
    uint32_t *base = NULL;
    if (tcb != NULL)
    {
        memcpy(&base, tcb + offsetof(StaticTask_t, pxDummy6), sizeof(base));
    }
    return base;
}

uint32_t vTaskStackSize(void)
{
    const uint8_t *tcb = Fault_Current_TCB();
    if (tcb == NULL)
    {
        return 0U;
    }
    const uintptr_t base = (uintptr_t) vTaskStackAddr();
    uintptr_t top;
    memcpy(&top, tcb + offsetof(StaticTask_t, pxDummy8), sizeof(top));
    // pxEndOfStack 是最高有效字，CmBacktrace 需要字数。
    const uintptr_t end = top + sizeof(StackType_t);
    return Fault_In_Task_RAM(base, end) && (top & 3U) == 0U ? (end - base) / sizeof(StackType_t) : 0U;
}

char *vTaskName(void)
{
    static char name[configMAX_TASK_NAME_LEN];
    const uint8_t *tcb = Fault_Current_TCB();
    if (tcb == NULL)
    {
        return "NO_TASK";
    }
    memcpy(name, tcb + offsetof(StaticTask_t, ucDummy7), sizeof(name) - 1U);
    name[sizeof(name) - 1U] = '\0';
    return name;
}
