/**
 * @file    sys_transport.h
 * @author  zzm
 * @brief   USB 启动、调试命令与分频遥测
 */

#ifndef SYS_TRANSPORT_H
#define SYS_TRANSPORT_H

#include <stdint.h>

class Class_Sys_Transport
{
  public:
    void Init();
    void Service();

  private:
    uint32_t Ticks = 0;
};

extern Class_Sys_Transport SYS_Transport;

#endif /* SYS_TRANSPORT_H */
