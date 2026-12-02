/**
 * @file bsp_key.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 板载按键
 * @version 0.1
 * @date 2025-08-15 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_KEY_H
#define BSP_KEY_H

/* Includes ------------------------------------------------------------------*/

#include "gpio.h"
#include "stm32h7xx_hal.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 按键状态
 *
 */
enum Enum_BSP_Key_Status
{
    BSP_Key_Status_FREE = 0,
    BSP_Key_Status_TRIG_FREE_PRESSED,
    BSP_Key_Status_TRIG_PRESSED_FREE,
    BSP_Key_Status_PRESSED,
};

/**
 * @brief Specialized, 板载独立按键
 *
 */
class Class_Key
{
  public:
    void Init();

    inline Enum_BSP_Key_Status Get_Key_Status() const;

    void TIM_1ms_Process_PeriodElapsedCallback();

    void TIM_50ms_Read_PeriodElapsedCallback();

  protected:
    // 按键未按下时 GPIO 状态
    const GPIO_PinState KEY_FREE_STATE = GPIO_PIN_SET;

    // 上一次按键电平
    GPIO_PinState Pre_GPIO_State = GPIO_PIN_SET;
    // 当前按键电平
    GPIO_PinState Now_GPIO_State = GPIO_PIN_SET;

    // 按键状态
    Enum_BSP_Key_Status Key_Status = BSP_Key_Status_FREE;
};

/* Exported variables --------------------------------------------------------*/

extern Class_Key BSP_Key;

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取按键状态
 *
 * @return Enum_BSP_Key_Status 按键状态
 */
inline Enum_BSP_Key_Status Class_Key::Get_Key_Status() const
{
    return (Key_Status);
}

#ifdef __cplusplus
extern "C"
{
#endif

    void BSP_Key_TIM_1ms_Process_PeriodElapsedCallback();
    void BSP_Key_TIM_50ms_Process_PeriodElapsedCallback();

#ifdef __cplusplus
}
#endif

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/