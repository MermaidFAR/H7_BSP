/**
 * @file    sys_init.cpp
 * @author  zzm
 * @brief   板级外设、时基与系统初始化入口
 */

/* Includes ------------------------------------------------------------------*/

#include "sys_init.h"

#include "SEGGER_SYSVIEW.h"
#include "bsp_adc.h"
#include "bsp_bmi088.h"
#include "bsp_buzzer.h"
#include "bsp_can.h"
#include "bsp_key.h"
#include "bsp_ospi.h"
#include "bsp_power.h"
#include "bsp_spi.h"
#include "bsp_uart.h"
#include "bsp_usb.h"
#ifdef H7_USB_USE_CHERRYUSB
#include "sys_virtual_fat.h"
#endif
#include "bsp_w25q64jv.h"
#include "bsp_ws2812.h"
#include "callback.h"
#include "erictool.h"
#include "sys_imu.h"
#include "sys_fault.h"
#include "sys_profile.h"
#include "sys_timestamp.h"
#include "usart.h"

/* Private variables ---------------------------------------------------------*/

// 全局初始化完成标志位
volatile bool init_finished = false;
static unsigned int init_errors = SYSTEM_INIT_ERROR_NONE;

/* Exported functions --------------------------------------------------------*/

extern "C" unsigned int System_Get_Init_Errors(void)
{
    return init_errors;
}

extern "C" void System_Init(void)
{
    init_finished = false;
    init_errors = SYSTEM_INIT_ERROR_NONE;

    SEGGER_SYSVIEW_Conf();
    // SEGGER_SYSVIEW_Stop();
    SYS_Timestamp.Init(&htim5);
    Sys_Profile_Init();
    Sys_Fault_Init();

    // 托管板载通信总线；按需接入的外部设备由应用层绑定对应回调。
    UART_Init(&huart1, nullptr);
    UART_Init(&huart2, nullptr);
    UART_Init(&huart3, nullptr);
    UART_Init(&huart5, nullptr);
    UART_Init(&huart6, nullptr);
    UART_Init(&huart7, nullptr);
    UART_Init(&huart10, nullptr);
#ifdef H7_USB_USE_CHERRYUSB
    USB_Init(EricTool_USB_Receive);
#else
    USB_Init(nullptr);
#endif

    // 陀螺仪 SPI 与 WS2812 SPI
    SPI_Init(&hspi2, SPI2_Callback);
    SPI_Init(&hspi6, nullptr);

    // 片外 Flash OSPI
    OSPI_Init(&hospi2, OSPI2_Polling_Callback, OSPI2_Rx_Callback, OSPI2_Tx_Callback);

    // TIM5 为后续器件初始化提供微秒时间基准，TIM4 控制唤醒由 init_finished 放行。
    HAL_TIM_Base_Start_IT(&htim4);
    HAL_TIM_Base_Start_IT(&htim5);

    System_IMU_Configure();
    if (!BSP_BMI088.Init())
    {
        init_errors |= SYSTEM_INIT_ERROR_BMI088;
    }

    BSP_WS2812.Init();
    BSP_Buzzer.Init();
    BSP_Key.Init();
#ifdef H7_USB_USE_CHERRYUSB
    if (BSP_Key.Get_Key_Status() == BSP_Key_Status_PRESSED)
    {
        Sys_Virtual_FAT_Boot_Export();
    }
#endif

    if (!BSP_W25Q64JV.Init())
    {
        init_errors |= SYSTEM_INIT_ERROR_FLASH;
    }
    if (!ADC_Init(&hadc1, 1))
    {
        init_errors |= SYSTEM_INIT_ERROR_ADC1;
    }

    BSP_Power.Init(true, true, true);
    EricTool_USB.Init();

    // 完成寄存器配置和 VQF 初始化后，再启动陀螺仪 FIFO 采集。
    if (BSP_BMI088.Is_Initialized())
    {
        BSP_BMI088.BMI088_Gyro.Start_FIFO_Acquisition();
    }

    init_finished = true;
}
