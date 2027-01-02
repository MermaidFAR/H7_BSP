#include "sys_timestamp.h"

uint64_t Read_From_C(void)
{
    return SYS_Timestamp_Get_Microsecond();
}
