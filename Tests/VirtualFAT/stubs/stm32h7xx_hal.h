#ifndef TEST_HAL_H
#define TEST_HAL_H
#include "stm32h7xx.h"
#include <stdlib.h>
struct RCC_PeriphCLKInitTypeDef { unsigned PeriphClockSelection, UsbClockSelection; };
struct GPIO_InitTypeDef { unsigned Pin, Mode, Pull, Speed, Alternate; };
enum { GPIO_PIN_11, GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_VERY_HIGH,
       GPIO_AF10_OTG1_HS, RCC_PERIPHCLK_USB, RCC_USBCLKSOURCE_HSI48, USB_OTG_GCCFG_PWRDWN };
#define USB_OTG_HS_PERIPH_BASE 0x40040000UL
#define Error_Handler() abort()
#define HAL_OK 0
#define HAL_RCCEx_PeriphCLKConfig(x) ((void)(x), HAL_OK)
#define HAL_PWREx_EnableUSBVoltageDetector()
#define __HAL_RCC_GPIOA_CLK_ENABLE()
#define HAL_GPIO_Init(p,g) ((void)(g))
#define HAL_GPIO_DeInit(p,g)
#define __HAL_RCC_USB_OTG_HS_CLK_ENABLE()
#define __HAL_RCC_USB_OTG_HS_CLK_DISABLE()
#define HAL_NVIC_SetPriority(a,b,c)
#define HAL_NVIC_EnableIRQ(n)
#define HAL_NVIC_DisableIRQ(n)
#define HAL_GetUIDw0() 1
#define HAL_GetUIDw1() 2
#define HAL_GetUIDw2() 3
struct Test_Clock { uint64_t Get_Current_Timestamp() { return 25; } };
inline Test_Clock SYS_Timestamp;
#endif
