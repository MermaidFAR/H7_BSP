#pragma once
#include <cstdint>
extern unsigned interrupt_mask;
inline uint32_t SYS_Enter_Critical() { unsigned saved = interrupt_mask; interrupt_mask = 1; return saved; }
inline void SYS_Exit_Critical(uint32_t saved) { interrupt_mask = saved; }

#include "../../../User_File/System/Critical/sys_atomic_copy.h"
