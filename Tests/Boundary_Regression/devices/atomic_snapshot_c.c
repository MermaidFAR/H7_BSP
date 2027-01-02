#include "sys_critical.h"

void copy_from_c(uint32_t out[2], const uint32_t in[2])
{
    SYS_Atomic_Copy_Bytes(out, in, 2U * sizeof(*in));
}
