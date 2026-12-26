/** @file sys_timestamp.h @author zzm @brief Simulated microsecond clock. */
#ifndef SYS_TIMESTAMP_H
#define SYS_TIMESTAMP_H
#include "cmsis_os2.h"
inline uint64_t SYS_Timestamp_Get_Microsecond() { return Now; }
#endif
