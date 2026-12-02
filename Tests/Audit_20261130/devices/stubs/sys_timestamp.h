#ifndef AUDIT_DEVICES_TIMESTAMP_H
#define AUDIT_DEVICES_TIMESTAMP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
uint64_t SYS_Timestamp_Get_Microsecond(void);
#ifdef __cplusplus
}

class Audit_Clock
{
  public:
    uint64_t Get_Now_Microsecond() const { return SYS_Timestamp_Get_Microsecond(); }
};
extern Audit_Clock SYS_Timestamp;
#endif
#endif
