/**
 * @file bsp_usb.h
 * @brief BSP: USB CDC virtual COM transport
 * @version 0.1
 * @date 2026-06-03
 */

#ifndef BSP_USB_H
#define BSP_USB_H

/* Includes ------------------------------------------------------------------*/

#include "stm32h7xx_hal.h"
#include "sys_timestamp.h"
#ifndef H7_USB_USE_CHERRYUSB
#include "usb_device.h"
#include "usbd_cdc_if.h"
#else
enum Enum_USB_Result
{
    USBD_OK = 0,
    USBD_BUSY = 1,
    USBD_FAIL = 3
};
#endif
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Exported macros -----------------------------------------------------------*/

#define USB_BUFFER_SIZE 512

    /* Exported types ------------------------------------------------------------*/

    /** @brief 接收回调运行在 USB 中断上下文，数据缓冲区借用至本次回调返回。 @author zzm */
    typedef void (*USB_Callback)(uint8_t *Buffer, uint16_t Length);

    struct Struct_USB_Manage_Object
    {
        USB_Callback Callback_Function;

        uint8_t Rx_Buffer_0[USB_BUFFER_SIZE];
        uint8_t Rx_Buffer_1[USB_BUFFER_SIZE];
        uint8_t *Rx_Buffer_Active;
        uint8_t *Rx_Buffer_Ready;

        // CDC 异步发送期间持有数据；当前 USB PCD 未启用 DMA。
        uint8_t Tx_Buffer[USB_BUFFER_SIZE];

        uint64_t Rx_Timestamp;
    };

    /* Exported variables --------------------------------------------------------*/

    extern struct Struct_USB_Manage_Object USB0_Manage_Object;

    /* Exported function declarations --------------------------------------------*/

    /** @brief TransportTask 启动一次。复合接口在 ST 兼容模式下不可用。 @author zzm */
    void USB_Device_Start(void);
    bool USB_Is_Configured(void);
    void USB_CLI_Set_Rx_Callback(USB_Callback callback);
    uint8_t USB_CLI_Transmit_Data(const uint8_t *data, uint16_t length);
    /** @brief WinUSB 双向帧为小端 uint16 长度及 1..512 字节载荷。 */
    void USB_WinUSB_Set_Rx_Callback(USB_Callback callback);
    uint8_t USB_WinUSB_Transmit_Data(const uint8_t *data, uint16_t length);
    /** @brief 仅在任务上下文调用。导出期间禁止运动。 */
    bool USB_MSC_Set_Export_Mode(bool enable);
    bool USB_MSC_Is_Export_Mode(void);

    void USB_Init(USB_Callback Callback_Function);

    // 复制 1..USB_BUFFER_SIZE 字节；忙时立即返回 USBD_BUSY，不覆盖在途帧。
    uint8_t USB_Transmit_Data(uint8_t *Data, uint16_t Length);

    void USB_ReceiveCallback(uint8_t *Buffer, uint16_t Size);

#ifdef __cplusplus
}
#endif

#endif /* BSP_USB_H */

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
