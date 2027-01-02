/**
 * @file    sys_identification.cpp
 * @author  zzm
 * @brief   激励的配置发布、运动联锁与状态快照
 */

#include "sys_identification.h"
#include "sys_critical.h"
#include "sys_safety.h"

__attribute__((section(".ram_d1_data"), aligned(32))) Class_Sys_Identification SYS_SysID;

bool Class_Sys_Identification::Start_PRBS(float amplitude, uint16_t bit_divider, float duration_s)
{
    Class_SysID_Excitation next;
    return amplitude <= 10.0f && duration_s <= 30.0f &&
           next.Init_PRBS(amplitude, bit_divider, duration_s) && Publish(next);
}

bool Class_Sys_Identification::Start_Chirp(float amplitude, float start_hz, float end_hz,
                                            float duration_s, bool log_sweep)
{
    Class_SysID_Excitation next;
    return amplitude <= 10.0f && duration_s <= 30.0f &&
           next.Init_Chirp(amplitude, start_hz, end_hz, duration_s, log_sweep) && Publish(next);
}

bool Class_Sys_Identification::Publish(Class_SysID_Excitation &next)
{
    if (!next.Start())
    {
        return false;
    }
    const uint32_t mask = SYS_Enter_Critical();
    const bool allowed = Sys_Safety_Is_Safe();
    if (allowed)
    {
        Pending = next;
        Start_Pending = true;
        Status = {next.Get_Mode(), 0.0f, 0.0f, true};
    }
    SYS_Exit_Critical(mask);
    return allowed;
}

void Class_Sys_Identification::Stop()
{
    const uint32_t mask = SYS_Enter_Critical();
    Start_Pending = false;
    Status = {Status.Mode, 0.0f, 0.0f, false};
    SYS_Exit_Critical(mask);
}

Struct_SysID_Status Class_Sys_Identification::Get_Status() const
{
    const uint32_t mask = SYS_Enter_Critical();
    const Struct_SysID_Status status = Status;
    SYS_Exit_Critical(mask);
    return status;
}

Struct_SysID_Status Class_Sys_Identification::Step_1kHz(bool safe)
{
    if (!safe)
    {
        Stop();
        return {};
    }

    // 只有控制任务操作 Active。其他任务只发布 Pending，扫频计算全程开中断。
    uint32_t mask = SYS_Enter_Critical();
    if (Start_Pending)
    {
        Active = Pending;
        Start_Pending = false;
    }
    const bool running = Status.Running;
    SYS_Exit_Critical(mask);
    if (!running)
    {
        return {};
    }

    Active.Step();
    const Struct_SysID_Status sample = {Active.Get_Mode(), Active.Get_Elapsed_Time(),
                                        Active.Get_Out(), Active.Is_Running()};
    mask = SYS_Enter_Critical();
    // 抢占期间收到停止或新配置，禁止旧结果覆盖新状态。
    const bool current = Status.Running && !Start_Pending;
    if (current)
    {
        Status = sample;
    }
    SYS_Exit_Critical(mask);
    return current ? sample : Struct_SysID_Status{};
}
