/**
 * @file    Status_Task.cpp
 * @author  zzm
 * @brief   20 Hz 健康状态与声光指示任务（上简下详：扩展设备与灯效写在顶部）
 */

#include "bsp_buzzer.h"
#include "bsp_ws2812.h"
#include "cmsis_os2.h"
#include "sys_health.h"
#include "user_task.h"

/* Private types -------------------------------------------------------------*/

struct Struct_Status_Loop
{
    uint32_t Period_Ticks;
    uint32_t Deadline;
    Enum_Sys_Health_State Previous_State;
    uint8_t Phase;
};

/* Private function declarations ---------------------------------------------*/

static void Status_Boot_Init(Struct_Status_Loop *loop);
static Enum_Sys_Health_State Status_Step_20Hz(Struct_Status_Loop *loop);
static void Status_Show_Health(Enum_Sys_Health_State state, uint8_t phase, bool state_changed);
static void Status_Wait_Next_20Hz(Struct_Status_Loop *loop);

/* Task entry ----------------------------------------------------------------*/

extern "C" void Status_Task(void *argument)
{
    (void) argument;

    Struct_Status_Loop loop = {};
    Status_Boot_Init(&loop);

    // [1] 注册外部设备健康探针（电机在 Init() 内已自动注册，此处可接遥控器、视觉、超电、传感器等）：
    //     Sys_Health_Register_Device(My_Device_Probe, &my_device);
    //     辅助设备在探针中设 sample->Optional = true，离线只告警不锁死控制许可。

    for (;;)
    {
        // 框架保底：执行 20 Hz 整车健康汇总并刷新默认 WS2812 灯效与蜂鸣器提示。
        const Enum_Sys_Health_State state = Status_Step_20Hz(&loop);

        // [2] 如需自定义状态判断、指示灯颜色或告警音效，在此读取 state / SYS_Health 并覆写。
        (void) state;

        Status_Wait_Next_20Hz(&loop);
    }
}

/* ==================== 框架内部辅助实现（一般无需修改） ==================== */

static void Status_Boot_Init(Struct_Status_Loop *loop)
{
    Sys_Health_Init();
    uint32_t period = (uint32_t) (((uint64_t) osKernelGetTickFreq() * SYS_HEALTH_PERIOD_MS + 999U) / 1000U);
    if (period == 0U)
    {
        period = 1U;
    }
    loop->Period_Ticks = period;
    loop->Deadline = osKernelGetTickCount();
    loop->Previous_State = HEALTH_DISABLED;
    loop->Phase = 0U;
}

static Enum_Sys_Health_State Status_Step_20Hz(Struct_Status_Loop *loop)
{
    Sys_Health_Update();
    const Enum_Sys_Health_State state = Sys_Health_Get_Overall_State();
    const bool state_changed = state != loop->Previous_State;
    if (state_changed)
    {
        loop->Phase = 0U;
        loop->Previous_State = state;
    }
    Status_Show_Health(state, loop->Phase, state_changed);
    loop->Phase = (uint8_t) ((loop->Phase + 1U) % 20U);
    return state;
}

static void Status_Show_Health(Enum_Sys_Health_State state, uint8_t phase, bool state_changed)
{
    const Struct_WS2812_Color *color = &WS2812_COLOR_BLACK;
    float frequency = 0.0f;

    switch (state)
    {
    case HEALTH_FAULT:
        if (phase % 4U < 2U)
        {
            color = &WS2812_COLOR_RED;
        }
        // 每秒短鸣一个 50 ms 周期，保持 5% 告警占空比。
        if (phase == 0U)
        {
            frequency = 2400.0f;
        }
        break;
    case HEALTH_OFFLINE:
        if (phase < 10U)
        {
            color = &WS2812_COLOR_YELLOW;
        }
        if (state_changed)
        {
            frequency = 800.0f;
        }
        break;
    case HEALTH_UNINIT:
    case HEALTH_STARTING:
    case HEALTH_WARN:
        if (phase % 10U < 5U)
        {
            color = state == HEALTH_WARN ? &WS2812_COLOR_BLUE : &WS2812_COLOR_CYAN;
        }
        break;
    case HEALTH_OK:
        color = &WS2812_COLOR_GREEN;
        break;
    default:
        break;
    }

    BSP_WS2812.Set_Color(*color, 0.2f);
    const float loudness = frequency > 0.0f && SYS_Health_Buzzer_Mute == 0U ? 0.2f : 0.0f;
    BSP_Buzzer.Set_Sound(frequency, loudness);
}

static void Status_Wait_Next_20Hz(Struct_Status_Loop *loop)
{
    loop->Deadline += loop->Period_Ticks;
    const uint32_t now = osKernelGetTickCount();
    if ((int32_t) (now - loop->Deadline) >= 0)
    {
        loop->Deadline = now + loop->Period_Ticks;
    }
    osDelayUntil(loop->Deadline);
}
