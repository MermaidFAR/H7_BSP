/**
 * @file    sys_status.cpp
 * @author  zzm
 * @brief   发布健康快照、观察供电及故障边沿并更新声光指示
 */

#include "sys_status.h"
#include "bsp_buzzer.h"
#include "bsp_ws2812.h"
#include "sys_event.h"

Class_Sys_Status SYS_Status;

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

void Class_Sys_Status::Init()
{
    Sys_Health_Init();
    Previous_State = HEALTH_DISABLED;
    Phase = 0U;
}

Enum_Sys_Health_State Class_Sys_Status::Update()
{
    Sys_Health_Update();
    Sys_Event_Observe_Health(SYS_Health);
    const Enum_Sys_Health_State state = Sys_Health_Get_Overall_State();
    const bool changed = state != Previous_State;
    if (changed)
    {
        Phase = 0U;
        Previous_State = state;
    }
    Status_Show_Health(state, Phase, changed);
    Phase = (uint8_t) ((Phase + 1U) % 20U);
    return state;
}
