/**
 * @file erictool.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief EricTool justfloat 调试工具（UART / USB CDC）
 * @version 0.2
 * @date 2025-09-22 0.1 新建（dm02_test）
 * @date 2026-06-01 0.2 适配 H7_BSP：UART 管理对象重命名，bzero→memset，重命名为 EricTool
 * @date 2026-06-03 0.3 恢复 USB CDC 版本
 *
 * @copyright USTC-RoboWalker (c) 2025-2026
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "erictool.h"

#include <math.h>
#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Class_EricTool_USB EricTool_USB;
Class_EricTool_UART EricTool_UART;

/* Private function declarations ---------------------------------------------*/

static bool EricTool_Store_Channels(const volatile float **dst,
                                    uint8_t *dst_count,
                                    uint8_t capacity,
                                    const volatile float *const *channels,
                                    uint8_t count);
static uint16_t EricTool_Pack_JustFloat(uint8_t *tx_buffer,
                                        const volatile float *const *channels,
                                        const uint8_t *count_ptr,
                                        uint32_t frame_tail);
static void EricTool_Parse_Command(const uint8_t *data,
                                   uint16_t length,
                                   const char **names,
                                   uint8_t count,
                                   int32_t *variable_index,
                                   float *variable_value);

/* Function prototypes -------------------------------------------------------*/

static bool EricTool_Store_Channels(const volatile float **dst,
                                    uint8_t *dst_count,
                                    uint8_t capacity,
                                    const volatile float *const *channels,
                                    uint8_t count)
{
    if (count > capacity || (count != 0U && channels == nullptr))
    {
        return false;
    }
    for (uint8_t i = 0; i < count; i++)
    {
        if (channels[i] == nullptr)
        {
            return false;
        }
    }

    const uint32_t primask = SYS_Enter_Critical();
    for (uint8_t i = 0; i < count; i++)
    {
        dst[i] = channels[i];
    }
    *dst_count = count;
    SYS_Exit_Critical(primask);
    return true;
}

static uint16_t EricTool_Pack_JustFloat(uint8_t *tx_buffer,
                                        const volatile float *const *channels,
                                        const uint8_t *count_ptr,
                                        uint32_t frame_tail)
{
    const volatile float *snapshot[ERICTOOL_MAX_CHANNELS] = {};

    const uint32_t primask = SYS_Enter_Critical();
    const uint8_t raw_count = *count_ptr;
    const uint8_t safe_count = raw_count <= ERICTOOL_MAX_CHANNELS ? raw_count : ERICTOOL_MAX_CHANNELS;
    for (uint8_t i = 0; i < safe_count; i++)
    {
        snapshot[i] = channels[i];
    }
    SYS_Exit_Critical(primask);

    for (uint8_t i = 0; i < safe_count; i++)
    {
        const float value = snapshot[i] != nullptr ? *snapshot[i] : 0.0f;
        memcpy(tx_buffer + (size_t) i * sizeof(float), &value, sizeof(float));
    }

    const size_t payload_bytes = (size_t) safe_count * sizeof(float);
    memcpy(tx_buffer + payload_bytes, &frame_tail, sizeof(frame_tail));
    return (uint16_t) (payload_bytes + sizeof(frame_tail));
}

void Class_EricTool_UART::Set_Data(const volatile float *const *Channels, uint8_t Count)
{
    (void) EricTool_Store_Channels(Data, &Data_Number, ERICTOOL_MAX_CHANNELS, Channels, Count);
}

void Class_EricTool_USB::Set_Data(const volatile float *const *Channels, uint8_t Count)
{
    (void) EricTool_Store_Channels(Data, &Data_Number, ERICTOOL_MAX_CHANNELS, Channels, Count);
}

/**
 * @brief 解析一条 variable:value# 指令；失败输出 index=-1、value=0。
 * @note 只读取 Length 范围，变量名最多 99 字节；支持负数、小数，不支持指数形式。
 */
static void EricTool_Parse_Command(const uint8_t *data,
                                   uint16_t length,
                                   const char **names,
                                   uint8_t count,
                                   int32_t *variable_index,
                                   float *variable_value)
{
    *variable_index = -1;
    *variable_value = 0.0f;
    if (data == nullptr || names == nullptr)
    {
        return;
    }

    uint16_t name_length = 0;
    while (name_length < length && name_length < ERICTOOL_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH &&
           data[name_length] != ':' && data[name_length] != 0)
    {
        ++name_length;
    }
    if (name_length == 0 || name_length >= length ||
        name_length >= ERICTOOL_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH || data[name_length] != ':')
    {
        return;
    }

    int32_t index = -1;
    for (int i = 0; i < count; ++i)
    {
        if (names[i] != nullptr && strlen(names[i]) == name_length &&
            memcmp(data, names[i], name_length) == 0)
        {
            index = i;
            break;
        }
    }
    if (index == -1)
    {
        return;
    }

    uint16_t cursor = name_length + 1;
    float sign = 1.0f;
    if (cursor < length && data[cursor] == '-')
    {
        sign = -1.0f;
        ++cursor;
    }

    float value = 0.0f;
    float decimal_scale = 1.0f;
    bool has_dot = false;
    bool has_digit = false;
    while (cursor < length && data[cursor] != '#')
    {
        const uint8_t ch = data[cursor++];
        if (ch == '.' && !has_dot)
        {
            has_dot = true;
        }
        else if (ch >= '0' && ch <= '9')
        {
            has_digit = true;
            if (has_dot)
            {
                decimal_scale *= 0.1f;
                value += (float) (ch - '0') * decimal_scale;
            }
            else
            {
                value = value * 10.0f + (float) (ch - '0');
            }
            if (Basic_Math_Is_Invalid_Float(value))
            {
                return;
            }
        }
        else
        {
            return;
        }
    }

    if (cursor == length || !has_digit)
    {
        return;
    }

    *variable_index = index;
    *variable_value = sign * value;
}

/**
 * @brief EricTool UART 初始化
 *
 * @param huart                       绑定的 UART 外设句柄
 * @param rx_variable_assignment_num  接收指令字典数量
 * @param rx_variable_assignment_list 接收指令字典列表指针（字符串指针数组）
 * @param frame_tail                  帧尾（justfloat 默认 0x7f800000）
 */
void Class_EricTool_UART::Init(const UART_HandleTypeDef *huart,
                               uint8_t rx_variable_assignment_num,
                               const char **rx_variable_assignment_list,
                               uint32_t frame_tail)
{
    Struct_UART_Manage_Object *manage = UART_Get_Manage_Object(huart);
    if (manage == nullptr)
    {
        return;
    }

    const uint32_t primask = SYS_Enter_Critical();
    UART_Manage_Object = manage;
    Rx_Variable_Num = rx_variable_assignment_num;
    Rx_Variable_List = rx_variable_assignment_list;
    Variable_Index = -1;
    Variable_Value = 0.0f;
    Frame_Tail = frame_tail;
    SYS_Exit_Critical(primask);
}

/**
 * @brief UART 接收完成回调（注册到 UART 回调链后由 bsp_uart 触发）
 *
 * @param Rx_Data 接收完毕的缓冲区指针
 * @param Length  本帧字节长度
 */
void Class_EricTool_UART::UART_RxCpltCallback(const uint8_t *Rx_Data, uint16_t Length)
{
    int32_t parsed_index = -1;
    float parsed_value = 0.0f;
    EricTool_Parse_Command(Rx_Data, Length, Rx_Variable_List, Rx_Variable_Num, &parsed_index, &parsed_value);

    const uint32_t primask = SYS_Enter_Critical();
    Variable_Index = parsed_index;
    Variable_Value = parsed_value;
    SYS_Exit_Critical(primask);
}

/**
 * @brief TIM 1ms 周期发送：打包并发送 justfloat 帧
 * @return HAL 发送状态；忙或失败时不排队，下次调用发送最新数据。
 */
uint8_t Class_EricTool_UART::TIM_1ms_Write_PeriodElapsedCallback()
{
    if (UART_Manage_Object == nullptr)
    {
        return HAL_ERROR;
    }

    const uint16_t frame_length = Pack_Frame();
    return UART_Transmit_Data(UART_Manage_Object->UART_Handler, Tx_Buffer, frame_length);
}

uint16_t Class_EricTool_UART::Pack_Frame()
{
    return EricTool_Pack_JustFloat(Tx_Buffer, Data, &Data_Number, Frame_Tail);
}

/**
 * @brief EricTool USB CDC 初始化
 *
 * @param rx_variable_assignment_num  接收指令字典数量
 * @param rx_variable_assignment_list 接收指令字典列表指针（字符串指针数组）
 * @param frame_tail                  帧尾（justfloat 默认 0x7f800000）
 */
void Class_EricTool_USB::Init(uint8_t rx_variable_assignment_num,
                              const char **rx_variable_assignment_list,
                              uint32_t frame_tail)
{
    const uint32_t primask = SYS_Enter_Critical();
    Rx_Variable_Num = rx_variable_assignment_num;
    Rx_Variable_List = rx_variable_assignment_list;
    Variable_Index = -1;
    Variable_Value = 0.0f;
    Frame_Tail = frame_tail;
    SYS_Exit_Critical(primask);
}

/**
 * @brief USB CDC 接收完成回调（注册到 USB 回调链后由 bsp_usb 触发）
 *
 * @param Rx_Data 接收完毕的缓冲区指针
 * @param Length  本帧字节长度
 */
void Class_EricTool_USB::USB_RxCallback(const uint8_t *Rx_Data, uint16_t Length)
{
    int32_t parsed_index = -1;
    float parsed_value = 0.0f;
    EricTool_Parse_Command(Rx_Data, Length, Rx_Variable_List, Rx_Variable_Num, &parsed_index, &parsed_value);

    const uint32_t primask = SYS_Enter_Critical();
    Variable_Index = parsed_index;
    Variable_Value = parsed_value;
    SYS_Exit_Critical(primask);
}

void EricTool_USB_Receive(uint8_t *data, uint16_t length)
{
    static uint8_t command[USB_BUFFER_SIZE] __attribute__((section(".dma_buffer"), aligned(32)));
    static uint16_t used;
    for (uint16_t i = 0; i < length; ++i)
    {
        if (used == 0 && (data[i] == '\r' || data[i] == '\n'))
        {
            continue;
        }
        if (used < sizeof(command))
        {
            command[used++] = data[i];
        }
        if (data[i] == '#')
        {
            EricTool_USB.USB_RxCallback(command, used);
            used = 0;
        }
    }
}

void Class_EricTool_USB::Set_Transport(Enum_EricTool_USB_Transport transport)
{
    __atomic_store_n(&Transport, transport, __ATOMIC_RELEASE);
}

/**
 * @brief TIM 1ms 周期发送：打包并通过 所选传输通道 发送 justfloat 帧
 * @return USB 发送状态（USBD_OK / USBD_BUSY / USBD_FAIL）
 */
uint8_t Class_EricTool_USB::TIM_1ms_Write_PeriodElapsedCallback()
{
    const uint16_t frame_length = Pack_Frame();
#ifdef H7_USB_USE_CHERRYUSB
    if (__atomic_load_n(&Transport, __ATOMIC_ACQUIRE) == ERICTOOL_USB_TRANSPORT_WINUSB)
    {
        return USB_WinUSB_Transmit_Data(Tx_Buffer, frame_length);
    }
#endif
    return USB_Transmit_Data(Tx_Buffer, frame_length);
}

uint16_t Class_EricTool_USB::Pack_Frame()
{
    return EricTool_Pack_JustFloat(Tx_Buffer, Data, &Data_Number, Frame_Tail);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
