/**
 * @file    bsp_usb_cherry.cpp
 * @author  zzm
 * @brief   DM-MC02 双 CDC、WinUSB 与只读 MSC
 */

#include "bsp_usb.h"
#include "main.h"
#include "sys_critical.h"
#include "sys_virtual_fat.h"
#include "core/usbd_core.h"
#include "usbd_cdc_acm.h"
#include "usbd_msc.h"
extern "C"
{
#include "usb_dwc2_param.h"
void USB_MSC_Register(struct usbd_interface *intf);
int USB_MSC_Copy_Sector(uint8_t *buffer, uint32_t length);
}
extern volatile bool init_finished;

static_assert(USB_OTG_HS_PERIPH_BASE == 0x40040000UL, "DM-MC02 USB peripheral");
extern "C" void dwc2_get_user_params(uint32_t, struct dwc2_user_params *params)
{
    static constexpr uint16_t tx[] = {32, 128, 16, 64, 16, 128, 128};
    *params = {};
    params->phy_type = DWC2_PHY_TYPE_PARAM_FS;
    params->device_dma_enable = false;
    params->device_rx_fifo_size = 256;
    memcpy(params->device_tx_fifo_size, tx, sizeof(tx));
    params->device_gccfg = USB_OTG_GCCFG_PWRDWN;
    params->b_session_valid_override = true;
}

extern "C" void usb_dc_low_level_init(uint8_t)
{
    RCC_PeriphCLKInitTypeDef clock = {};
    clock.PeriphClockSelection = RCC_PERIPHCLK_USB;
    clock.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
    if (HAL_RCCEx_PeriphCLKConfig(&clock) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_PWREx_EnableUSBVoltageDetector();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF10_OTG1_HS;
    HAL_GPIO_Init(GPIOA, &gpio);
    __HAL_RCC_USB_OTG_HS_CLK_ENABLE();
    HAL_NVIC_SetPriority(OTG_HS_IRQn, 11, 0);
    HAL_NVIC_EnableIRQ(OTG_HS_IRQn);
}

extern "C" void usb_dc_low_level_deinit(uint8_t)
{
    HAL_NVIC_DisableIRQ(OTG_HS_IRQn);
    __HAL_RCC_USB_OTG_HS_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);
}

// bcdUSB 2.10 使 Windows 请求 BOS。开发用 VID/PID，量产前换为获授权的组合。
static const uint8_t Device[] = {
    USB_DEVICE_DESCRIPTOR_INIT(0x0210, 0xef, 2, 1, 0xcafe, 0x4723, 0x0100, 1)};
static constexpr uint16_t Config_Length = 9 + 2 * CDC_ACM_DESCRIPTOR_LEN + 23 + MSC_DESCRIPTOR_LEN;
static const uint8_t Config[] = {
    USB_CONFIG_DESCRIPTOR_INIT(Config_Length, 6, 1, 0x80, 100),
    CDC_ACM_DESCRIPTOR_INIT(0, 0x82, 1, 0x81, 64, 4),
    CDC_ACM_DESCRIPTOR_INIT(2, 0x84, 3, 0x83, 64, 5),
    9, 4, 4, 0, 2, 0xff, 0, 0, 6,
    7, 5, 5, 2, 64, 0, 0,
    7, 5, 0x85, 2, 64, 0, 0,
    MSC_DESCRIPTOR_INIT(5, 6, 0x86, 64, 7)};
static_assert(sizeof(Config) == Config_Length, "Composite configuration length");

// MS OS 2.0: set / configuration index 0 / function 4 / WINUSB / REG_MULTI_SZ.
struct Struct_USB_MS_OS_Set
{
    uint8_t Header[54];
    char16_t Property[21];
    uint16_t Value_Size;
    char16_t Value[40];
};
static const Struct_USB_MS_OS_Set MS_Set = {
    {10, 0, 0, 0, 0, 0, 3, 6, 178, 0,
     8, 0, 1, 0, 0, 0, 168, 0,
     8, 0, 2, 0, 4, 0, 160, 0,
     20, 0, 3, 0, 'W', 'I', 'N', 'U', 'S', 'B', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
     132, 0, 4, 0, 7, 0, 42, 0},
    u"DeviceInterfaceGUIDs", 80, u"{FFAA4316-57DD-416F-8E32-B7783410F455}"};
static_assert(sizeof(MS_Set) == 178, "MS OS 2.0 set length");
static const uint8_t BOS_Data[] = {
    5, 15, 33, 0, 1, 28, 16, 5, 0,
    0xdf, 0x60, 0xdd, 0xd8, 0x89, 0x45, 0xc7, 0x4c,
    0x9c, 0xd2, 0x65, 0x9d, 0x9e, 0x64, 0x8a, 0x9f,
    0, 0, 3, 6, sizeof(MS_Set), 0, 0x21, 0};
static const usb_bos_descriptor BOS = {BOS_Data, sizeof(BOS_Data)};
static const usb_msosv2_descriptor MS_OS = {(const uint8_t *) &MS_Set, sizeof(MS_Set), 0x21};
static char Serial[25];

static const uint8_t *Get_Device(uint8_t) { return Device; }
static const uint8_t *Get_Config(uint8_t) { return Config; }
static const char *Get_String(uint8_t, uint8_t index)
{
    static const char *const strings[] = {
        "\x09\x04", "Echo", "CAT_BSP", Serial, "EricTool", "CLI", "Telemetry", "Export"};
    return index < sizeof(strings) / sizeof(strings[0]) ? strings[index] : nullptr;
}
static const usb_descriptor Descriptors = {
    Get_Device, Get_Config, nullptr, nullptr, Get_String, nullptr, &MS_OS, nullptr, &BOS};
static usbd_interface Interfaces[6];

struct Struct_USB_Pipe
{
    alignas(32) uint8_t Rx[64];
    alignas(32) uint8_t Tx[USB_BUFFER_SIZE + 2];
};
static USB_NOCACHE_RAM_SECTION Struct_USB_Pipe Pipes[3];
static USB_NOCACHE_RAM_SECTION uint8_t Command[USB_BUFFER_SIZE];
static USB_Callback CLI_Rx, Win_Rx;
static volatile bool Busy[3];
static bool Started;
static uint16_t Received, Expected;

void USB_Init(USB_Callback callback)
{
    const uint32_t mask = SYS_Enter_Critical();
    memset(&USB0_Manage_Object, 0, sizeof(USB0_Manage_Object));
    USB0_Manage_Object.Callback_Function = callback;
    USB0_Manage_Object.Rx_Buffer_Active = Pipes[0].Rx;
    SYS_Exit_Critical(mask);
}

void USB_ReceiveCallback(uint8_t *buffer, uint16_t size)
{
    if (!init_finished || buffer == nullptr || size > USB_BUFFER_SIZE)
    {
        return;
    }
    USB0_Manage_Object.Rx_Timestamp = SYS_Timestamp_Get_Microsecond();
    USB0_Manage_Object.Rx_Buffer_Ready = buffer;
    if (USB0_Manage_Object.Callback_Function != nullptr)
    {
        USB0_Manage_Object.Callback_Function(buffer, size);
    }
}

void USB_CLI_Set_Rx_Callback(USB_Callback callback)
{
    __atomic_store_n(&CLI_Rx, callback, __ATOMIC_RELEASE);
}

void USB_WinUSB_Set_Rx_Callback(USB_Callback callback)
{
    __atomic_store_n(&Win_Rx, callback, __ATOMIC_RELEASE);
}

// 接收按字节流解帧，支持分包和粘包。非法长度丢弃本包剩余数据。
static void Parse_WinUSB(const uint8_t *data, uint32_t size)
{
    for (uint32_t i = 0; i < size; ++i)
    {
        if (Received == 0)
        {
            Expected = data[i];
        }
        else if (Received == 1)
        {
            Expected |= (uint16_t) data[i] << 8;
            if (Expected == 0 || Expected > USB_BUFFER_SIZE)
            {
                Received = 0;
                return;
            }
        }
        else
        {
            Command[Received - 2] = data[i];
        }
        if (++Received == Expected + 2U)
        {
            USB_Callback callback = __atomic_load_n(&Win_Rx, __ATOMIC_ACQUIRE);
            if (callback != nullptr)
            {
                callback(Command, Expected);
            }
            Received = 0;
        }
    }
}

static void On_Out(uint8_t bus, uint8_t ep, uint32_t size)
{
    uint8_t *data = Pipes[ep / 2].Rx;
    if (ep == 1)
    {
        USB_ReceiveCallback(data, (uint16_t) size);
    }
    else if (ep == 3)
    {
        USB_Callback callback = __atomic_load_n(&CLI_Rx, __ATOMIC_ACQUIRE);
        if (callback != nullptr)
        {
            callback(data, (uint16_t) size);
        }
    }
    else
    {
        Parse_WinUSB(data, size);
    }
    usbd_ep_start_read(bus, ep, data, 64);
}

static void On_In(uint8_t bus, uint8_t ep, uint32_t size)
{
    if (size && size % 64U == 0 && usbd_ep_start_write(bus, ep, nullptr, 0) == 0)
    {
        return;
    }
    Busy[(ep & 0x7fU) / 2U] = false;
}

static void On_Event(uint8_t bus, uint8_t event)
{
    if (event != USBD_EVENT_RESET && event != USBD_EVENT_DISCONNECTED && event != USBD_EVENT_CONFIGURED)
    {
        return;
    }
    Received = 0;
    for (uint8_t i = 0; i < 3; ++i)
    {
        Busy[i] = false;
        if (event == USBD_EVENT_CONFIGURED)
        {
            usbd_ep_start_read(bus, 1 + i * 2, Pipes[i].Rx, 64);
        }
    }
}

bool USB_Is_Configured(void)
{
    return Started && usb_device_is_configured(0) && !usb_device_is_suspend(0);
}

static uint8_t Send(uint8_t index, const uint8_t *data, uint16_t length)
{
    if (data == nullptr || length == 0 || length > USB_BUFFER_SIZE)
    {
        return USBD_FAIL;
    }
    const uint32_t mask = SYS_Enter_Critical();
    uint8_t result = USBD_FAIL;
    if (USB_Is_Configured())
    {
        result = USBD_BUSY;
        if (!Busy[index])
        {
            uint8_t *tx = Pipes[index].Tx;
            const uint16_t prefix = index == 2 ? 2 : 0;
            if (prefix)
            {
                tx[0] = (uint8_t) length;
                tx[1] = (uint8_t) (length >> 8);
            }
            memcpy(tx + prefix, data, length);
            Busy[index] = usbd_ep_start_write(0, 0x81 + index * 2, tx, length + prefix) == 0;
            result = Busy[index] ? USBD_OK : USBD_FAIL;
        }
    }
    SYS_Exit_Critical(mask);
    return result;
}

uint8_t USB_Transmit_Data(uint8_t *data, uint16_t length) { return Send(0, data, length); }
uint8_t USB_CLI_Transmit_Data(const uint8_t *data, uint16_t length) { return Send(1, data, length); }
uint8_t USB_WinUSB_Transmit_Data(const uint8_t *data, uint16_t length) { return Send(2, data, length); }
bool USB_MSC_Set_Export_Mode(bool enable) { return Sys_Virtual_FAT_Set_Export_Mode(enable); }
bool USB_MSC_Is_Export_Mode(void) { return Sys_Virtual_FAT_Is_Ready(); }

extern "C" void usbd_msc_get_cap(uint8_t, uint8_t, uint32_t *count, uint32_t *size)
{
    uint16_t block;
    Sys_Virtual_FAT_Get_Capacity(count, &block);
    *size = block;
}

extern "C" int usbd_msc_sector_read(uint8_t, uint8_t, uint32_t, uint8_t *buffer, uint32_t length)
{
    return USB_MSC_Copy_Sector(buffer, length);
}

extern "C" int usbd_msc_sector_write(uint8_t, uint8_t, uint32_t, uint8_t *, uint32_t)
{
    return -1;
}

void USB_Device_Start(void)
{
    if (Started)
    {
        return;
    }
    static usbd_endpoint endpoints[] = {
        {1, On_Out}, {0x81, On_In}, {3, On_Out}, {0x83, On_In}, {5, On_Out}, {0x85, On_In}};
    const uint32_t uid[] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
    for (unsigned i = 0; i < 24; ++i)
    {
        Serial[i] = "0123456789ABCDEF"[(uid[i / 8] >> (4 * (7 - i % 8))) & 15U];
    }
    usbd_desc_register(0, &Descriptors);
    for (uint8_t i = 0; i < 4; ++i)
    {
        usbd_add_interface(0, usbd_cdc_acm_init_intf(0, &Interfaces[i]));
    }
    usbd_add_interface(0, &Interfaces[4]);
    for (unsigned i = 0; i < sizeof(endpoints) / sizeof(endpoints[0]); ++i)
    {
        usbd_add_endpoint(0, &endpoints[i]);
    }
    USB_MSC_Register(&Interfaces[5]);
    if (usbd_initialize(0, USB_OTG_HS_PERIPH_BASE, On_Event) != 0)
    {
        Error_Handler();
    }
    Started = true;
}
