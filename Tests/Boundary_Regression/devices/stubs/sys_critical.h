#ifndef AUDIT_DEVICES_CRITICAL_H
#define AUDIT_DEVICES_CRITICAL_H

#include <stdint.h>

#ifndef __DMB
#define __DMB() ((void) 0)
#endif

#ifdef __cplusplus
extern "C" {
#endif
uint32_t SYS_Enter_Critical(void);
void SYS_Exit_Critical(uint32_t saved);
#ifdef __cplusplus
}
#endif

#include "../../../../User_File/System/Critical/sys_atomic_copy.h"

#endif
