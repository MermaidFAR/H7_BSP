/**
 * @file    sys_identification.h
 * @author  zzm
 * @brief   1 kHz 辨识激励服务。各任务可请求启停，控制任务统一推进
 */

#ifndef SYS_IDENTIFICATION_H
#define SYS_IDENTIFICATION_H

#include "alg_sysid_excitation.h"

struct Struct_SysID_Status
{
    Enum_SysID_Excitation_Mode Mode;
    float Elapsed_s;
    float Out;
    bool Running;
};

class Class_Sys_Identification
{
  public:
    /** @brief 仅限任务调用。参数无效或运动许可关闭时返回 false，保持原配置。 */
    bool Start_PRBS(float amplitude, uint16_t bit_divider, float duration_s);
    bool Start_Chirp(float amplitude, float start_hz, float end_hz, float duration_s, bool log_sweep = false);
    void Stop();
    Struct_SysID_Status Get_Status() const;
    float Get_Out() const { return Get_Status().Out; }
    bool Is_Running() const { return Get_Status().Running; }

  private:
    bool Publish(Class_SysID_Excitation &next);
    Struct_SysID_Status Status = {};
    Class_SysID_Excitation Pending;
    bool Start_Pending = false;

    friend class Class_Sys_Control;
    Struct_SysID_Status Step_1kHz(bool safe);
    Class_SysID_Excitation Active;
};

extern Class_Sys_Identification SYS_SysID;

#endif /* SYS_IDENTIFICATION_H */
