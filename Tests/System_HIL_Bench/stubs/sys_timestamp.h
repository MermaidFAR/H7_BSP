#ifndef HIL_SYS_TIMESTAMP_H
#define HIL_SYS_TIMESTAMP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
uint64_t SYS_Timestamp_Get_Microsecond(void);
#ifdef __cplusplus
}

struct Hil_Timestamp
{
    uint64_t Get_Now_Microsecond() const { return SYS_Timestamp_Get_Microsecond(); }
};
inline Hil_Timestamp SYS_Timestamp;
#endif
#endif
