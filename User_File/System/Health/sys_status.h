/**
 * @file    sys_status.h
 * @author  zzm
 * @brief   整车巡检与默认声光指示
 */

#ifndef SYS_STATUS_H
#define SYS_STATUS_H

#include "sys_health.h"

class Class_Sys_Status
{
  public:
    void Init();
    Enum_Sys_Health_State Update();

  private:
    Enum_Sys_Health_State Previous_State = HEALTH_DISABLED;
    uint8_t Phase = 0;
};

extern Class_Sys_Status SYS_Status;

#endif /* SYS_STATUS_H */
