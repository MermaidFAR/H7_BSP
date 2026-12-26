/**
 * @file erictool.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief EricTool justfloat 调试工具（UART / USB CDC）
 * @version 0.2
 * @date 2025-09-22 0.1 新建（dm02_test）
 * @date 2026-06-01 0.2 适配 H7_BSP：UART 管理对象命名，重命名为 EricTool
 * @date 2026-06-03 0.3 恢复 USB CDC 版本
 *
 * @copyright USTC-RoboWalker (c) 2025-2026
 *
 */

#ifndef ERICTOOL_H
#define ERICTOOL_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"
#include "bsp_uart.h"
#include "bsp_usb.h"
#include "sys_critical.h"

#include <stdarg.h>

/* Exported macros -----------------------------------------------------------*/

#define ERICTOOL_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH (100)
#define ERICTOOL_MAX_CHANNELS (24)
#define ERICTOOL_DEFAULT_FRAME_TAIL (0x7f800000U)
#define ERICTOOL_TX_BUFFER_SIZE (ERICTOOL_MAX_CHANNELS * sizeof(float) + sizeof(uint32_t))

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, EricTool justfloat 串口调试工具（UART 版本）
 * @note  上行：justfloat 帧（N×float + 4B 帧尾 0x7f800000）
 *        下行：文本指令 "variable:value#"，成功后可读取字典索引和值；非法帧返回索引 -1、值 0
 */
class Class_EricTool_UART
{
  public:
    void Init(const UART_HandleTypeDef *huart,
              uint8_t rx_variable_assignment_num = 0,
              const char **rx_variable_assignment_list = nullptr,
              uint32_t frame_tail = ERICTOOL_DEFAULT_FRAME_TAIL);

    inline int32_t Get_Variable_Index() const;
    inline float Get_Variable_Value() const;

    void Set_Data(const volatile float *const *Channels, uint8_t Count);
    inline void Set_Data(int Number, ...);

    void UART_RxCpltCallback(const uint8_t *Rx_Data, uint16_t Length);
    uint8_t TIM_1ms_Write_PeriodElapsedCallback();

  protected:
    Struct_UART_Manage_Object *UART_Manage_Object = nullptr;
    uint8_t Rx_Variable_Num = 0;
    const char **Rx_Variable_List = nullptr;
    uint32_t Frame_Tail = ERICTOOL_DEFAULT_FRAME_TAIL;

    uint8_t Tx_Buffer[ERICTOOL_TX_BUFFER_SIZE] = {};
    const volatile float *Data[ERICTOOL_MAX_CHANNELS] = {};
    uint8_t Data_Number = 0;
    volatile int32_t Variable_Index = -1;
    volatile float Variable_Value = 0.0f;

    uint16_t Pack_Frame();
};

enum Enum_EricTool_USB_Transport
{
    ERICTOOL_USB_TRANSPORT_CDC0,
    ERICTOOL_USB_TRANSPORT_WINUSB
};

/** @brief CDC0 字节流按 # 分帧，交给全局 EricTool_USB。 @author zzm */
void EricTool_USB_Receive(uint8_t *data, uint16_t length);

/**
 * @brief Reusable, EricTool justfloat 调试工具（USB CDC 版本）
 * @note  上行：justfloat 帧（N×float + 4B 帧尾 0x7f800000）
 *        下行：文本指令 "variable:value#"，成功后可读取字典索引和值；非法帧返回索引 -1、值 0
 */
class Class_EricTool_USB
{
  public:
    /** @brief 仅切换遥测输出，CDC0 命令接收和 WinUSB 命令回调独立。 @author zzm */
    void Set_Transport(Enum_EricTool_USB_Transport transport);
    Enum_EricTool_USB_Transport Get_Transport() const
    {
        return __atomic_load_n(&Transport, __ATOMIC_ACQUIRE);
    }
    void Init(uint8_t rx_variable_assignment_num = 0,
              const char **rx_variable_assignment_list = nullptr,
              uint32_t frame_tail = ERICTOOL_DEFAULT_FRAME_TAIL);

    inline int32_t Get_Variable_Index() const;
    inline float Get_Variable_Value() const;

    void Set_Data(const volatile float *const *Channels, uint8_t Count);
    inline void Set_Data(int Number, ...);

    void USB_RxCallback(const uint8_t *Rx_Data, uint16_t Length);
    uint8_t TIM_1ms_Write_PeriodElapsedCallback();

  protected:
    Enum_EricTool_USB_Transport Transport = ERICTOOL_USB_TRANSPORT_CDC0;
    uint8_t Rx_Variable_Num = 0;
    const char **Rx_Variable_List = nullptr;
    uint32_t Frame_Tail = ERICTOOL_DEFAULT_FRAME_TAIL;

    uint8_t Tx_Buffer[ERICTOOL_TX_BUFFER_SIZE] = {};
    const volatile float *Data[ERICTOOL_MAX_CHANNELS] = {};
    uint8_t Data_Number = 0;
    volatile int32_t Variable_Index = -1;
    volatile float Variable_Value = 0.0f;

    uint16_t Pack_Frame();
};

/* Exported variables --------------------------------------------------------*/

extern Class_EricTool_USB EricTool_USB;
extern Class_EricTool_UART EricTool_UART;

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取当前接收的指令在指令字典中的编号
 *
 * @return int32_t 指令编号，-1 表示未匹配
 */
inline int32_t Class_EricTool_UART::Get_Variable_Index() const
{
    const uint32_t primask = SYS_Enter_Critical();
    const int32_t index = Variable_Index;
    SYS_Exit_Critical(primask);
    return (index);
}

/**
 * @brief 获取当前接收的指令值
 *
 * @return float 指令数值
 */
inline float Class_EricTool_UART::Get_Variable_Value() const
{
    const uint32_t primask = SYS_Enter_Critical();
    const float value = Variable_Value;
    SYS_Exit_Critical(primask);
    return (value);
}

/**
 * @brief 设置需要发送的变量数据（可变参数，须全部传入非空 const volatile float *）
 *
 * @param Number 数据数量
 * @param ...    各变量的指针（const volatile float *）
 */
inline void Class_EricTool_UART::Set_Data(int Number, ...)
{
    if (Number < 0 || Number > ERICTOOL_MAX_CHANNELS)
    {
        return;
    }

    const volatile float *channels[ERICTOOL_MAX_CHANNELS] = {};
    va_list data_ptr;
    va_start(data_ptr, Number);
    for (int i = 0; i < Number; i++)
    {
        channels[i] = va_arg(data_ptr, const volatile float *);
    }
    va_end(data_ptr);

    Set_Data(channels, (uint8_t) Number);
}

/**
 * @brief 获取当前接收的指令在指令字典中的编号
 *
 * @return int32_t 指令编号，-1 表示未匹配
 */
inline int32_t Class_EricTool_USB::Get_Variable_Index() const
{
    const uint32_t primask = SYS_Enter_Critical();
    const int32_t index = Variable_Index;
    SYS_Exit_Critical(primask);
    return (index);
}

/**
 * @brief 获取当前接收的指令值
 *
 * @return float 指令数值
 */
inline float Class_EricTool_USB::Get_Variable_Value() const
{
    const uint32_t primask = SYS_Enter_Critical();
    const float value = Variable_Value;
    SYS_Exit_Critical(primask);
    return (value);
}

/**
 * @brief 设置需要发送的变量数据（可变参数，须全部传入非空 const volatile float *）
 *
 * @param Number 数据数量
 * @param ...    各变量的指针（const volatile float *）
 */
inline void Class_EricTool_USB::Set_Data(int Number, ...)
{
    if (Number < 0 || Number > ERICTOOL_MAX_CHANNELS)
    {
        return;
    }

    const volatile float *channels[ERICTOOL_MAX_CHANNELS] = {};
    va_list data_ptr;
    va_start(data_ptr, Number);
    for (int i = 0; i < Number; i++)
    {
        channels[i] = va_arg(data_ptr, const volatile float *);
    }
    va_end(data_ptr);

    Set_Data(channels, (uint8_t) Number);
}

#endif // !ERICTOOL_H

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
