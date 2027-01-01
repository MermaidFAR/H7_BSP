/**
 * @file    Control_Task.cpp
 * @author  zzm
 * @brief   1 kHz 主控制任务入口（上简下详：业务写在顶部，框架保底在下方）
 */

#include "bsp_can.h"
#include "sys_blackbox.h"
#include "sys_cli.h"
#include "sys_health.h"
#include "sys_profile.h"
#include "sys_timestamp.h"
#ifdef H7_USB_USE_CHERRYUSB
#include "sys_virtual_fat.h"
#endif
#include "user_task.h"

/* Private types -------------------------------------------------------------*/

struct Struct_Control_Step
{
    uint32_t Start_Cycles;
    uint64_t Now_us;
    float SysID_Out;
    bool Safe;
    bool Exporting;
    bool SysID_Active;
    uint16_t Blackbox_User_Mask;
    float Blackbox_User_Values[9];
};

/* Private function declarations ---------------------------------------------*/

static Struct_Control_Step Control_Begin_Step_1kHz(void);
static inline void Control_Set_Blackbox_Value(Struct_Control_Step *step, uint8_t channel, float value);
static void Control_End_Step_1kHz(const Struct_Control_Step *step);

/* Task entry ----------------------------------------------------------------*/

extern "C" void Control_Task(void *argument)
{
    (void) argument;

    // [1] 上电初始化（调度优先级 osPriorityHigh1，介于 BMI088 解算与 CAN 发送之间）：
    //     在此初始化电机、控制器和状态机；内置电机在 Init() 内会自动注册健康探针与 CAN 回调。

    for (;;)
    {
        // 框架保底：等待 TIM4 1 kHz 节拍、计时起点、健康与 U 盘导出判断、CAN 运动门控、CLI 扫频步进。
        Struct_Control_Step step = Control_Begin_Step_1kHz();

        if (step.Safe)
        {
            // [2] 正常 1 kHz 控制分支（CAN 运动门控已开启）：
            //     常用输入：BSP_BMI088.Get_Euler_Angle() / Get_Gyro_Body()，step.Now_us，
            //              step.SysID_Active ? step.SysID_Out : 0.0f（CLI 扫频激励，可忽略）
            //     在此读取反馈、计算控制输出并下发给电机/执行器。
        }
        else
        {
            // [3] 不安全/停机分支（欠压、关键设备离线/故障或 U 盘导出中）：
            //     框架已自动关闭 CAN 运动门控并清空待发运动帧；
            //     在此复位积分项，并按各电机协议发送失能或零力矩帧。
        }

        // [4] 可选黑匣子追加（500 Hz）：通道 0(电压) 与 1(SysID) 由框架自动填充；
        //     如需记录业务变量，调用 Control_Set_Blackbox_Value(&step, 2..10, value)。
        Control_End_Step_1kHz(&step);
    }
}

/* ==================== 框架内部辅助实现（一般无需修改） ==================== */

static Struct_Control_Step Control_Begin_Step_1kHz(void)
{
    osThreadFlagsWait(0x0001, osFlagsWaitAny, osWaitForever);

    Struct_Control_Step step = {};
    step.Start_Cycles = Sys_Profile_Begin();
    step.Now_us = SYS_Timestamp_Get_Microsecond();
#ifdef H7_USB_USE_CHERRYUSB
    step.Exporting = Sys_Virtual_FAT_Stop_Required();
#else
    step.Exporting = false;
#endif
    step.Safe = !step.Exporting && Sys_Health_Is_Safe();
    step.SysID_Out = Sys_CLI_Step_SysID_1kHz(step.Safe, &step.SysID_Active);

    if (step.Safe)
    {
        BSP_CAN_SetMotionAllowed(true);
    }
    else
    {
        BSP_CAN_SetMotionAllowed(false);
        BSP_CAN_DiscardPendingSlots();
    }
    return step;
}

static inline void Control_Set_Blackbox_Value(Struct_Control_Step *step, uint8_t channel, float value)
{
    if (step == nullptr || channel < 2U || channel > 10U)
    {
        return;
    }
    step->Blackbox_User_Mask |= (uint16_t) (1U << channel);
    step->Blackbox_User_Values[channel - 2U] = value;
}

static void Control_End_Step_1kHz(const Struct_Control_Step *step)
{
    // 500 Hz。激励首拍对齐采样相位，避免漏掉仅持续一拍的激励。
    // 通道 0 为母线电压（V），通道 1 为激励参考值，不直接驱动执行器；通道 2..10 供应用追加。
    static bool sample, was_active;
    sample = !sample || (step->SysID_Active && !was_active);
    was_active = step->SysID_Active;
    if (sample && !step->Exporting)
    {
        Struct_Sys_Blackbox_Frame frame = {};
        frame.Timestamp_us = step->Now_us;
        frame.Flags = step->Safe ? (uint16_t) SYS_BLACKBOX_SAFE : 0U;
        frame.Channel_Mask = (uint16_t) (1U | step->Blackbox_User_Mask);
        frame.Values[0] = SYS_Health.Power_Voltage_V;
        if (step->SysID_Active)
        {
            frame.Flags |= SYS_BLACKBOX_SYSID_ACTIVE;
            frame.Channel_Mask |= (1U << 1);
            frame.Values[1] = step->SysID_Out;
        }
        for (uint8_t ch = 2U; ch <= 10U; ++ch)
        {
            if ((step->Blackbox_User_Mask & (1U << ch)) != 0U)
            {
                frame.Values[ch] = step->Blackbox_User_Values[ch - 2U];
            }
        }
        Sys_Blackbox_Push(&frame);
    }
    Sys_Profile_End(SYS_PROFILE_SLOT_CONTROL_LOOP, step->Start_Cycles, 1000U);
}
