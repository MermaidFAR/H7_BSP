#pragma once
#include <stdint.h>

struct TIM_TypeDef
{
    volatile uint32_t CNT;
    bool Update;
    bool Wrap_On_Flag_Read;
};

struct TIM_HandleTypeDef
{
    TIM_TypeDef *Instance;
};

enum { RESET = 0, TIM_FLAG_UPDATE = 1 };

inline bool __HAL_TIM_GET_FLAG(TIM_HandleTypeDef *timer, uint32_t)
{
    auto &hw = *timer->Instance;
    if (hw.Wrap_On_Flag_Read)
    {
        hw.Wrap_On_Flag_Read = false;
        hw.CNT = 2;
        hw.Update = true;
    }
    return hw.Update;
}
