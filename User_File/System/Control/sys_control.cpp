/**
 * @file    sys_control.cpp
 * @author  zzm
 * @brief   TIM4 控制周期与各系统服务的调用顺序
 */

#include "sys_control.h"
#include "cmsis_os2.h"
#include "sys_blackbox.h"
#include "sys_health.h"
#include "sys_identification.h"
#include "sys_profile.h"
#include "sys_safety.h"
#include "sys_timestamp.h"

Class_Sys_Control SYS_Control;
static Struct_SysID_Status Excitation;

void Class_Sys_Control::Begin()
{
    osThreadFlagsWait(0x0001U, osFlagsWaitAny, osWaitForever);
    Start_Cycles = Sys_Profile_Begin();
    Cycle_Start_us = SYS_Timestamp_Get_Microsecond();
    Safe = Sys_Safety_Update_Motion();
    Excitation = SYS_SysID.Step_1kHz(Safe);
}

void Class_Sys_Control::End()
{
    SYS_Blackbox.Sample_1kHz(Cycle_Start_us, Safe, SYS_Health.Power_Voltage_V, Excitation.Running, Excitation.Out);
    Sys_Profile_End(SYS_PROFILE_SLOT_CONTROL_LOOP, Start_Cycles, 1000U);
}
