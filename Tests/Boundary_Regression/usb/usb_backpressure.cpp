#include "bsp_usb.h"
#include "usbd_core.h"
#include <stdio.h>
#include <stdlib.h>

USBD_HandleTypeDef hUsbDeviceHS;
volatile bool init_finished = true;
unsigned interrupt_mask;
extern uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
static USBD_CDC_HandleTypeDef cdc;
static bool usb_interrupt_enabled = true;
static bool disconnect_before_commit;
static uint8_t *out_buffer;
static uint8_t *received_buffer;
static uint16_t received_size;
static unsigned submissions;

static void require(bool condition, const char *message)
{
    if (!condition)
    {
        fprintf(stderr, "%s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void disconnect()
{
    require(USBD_Interface_fops_HS.DeInit() == USBD_OK, "CDC DeInit");
    hUsbDeviceHS.dev_state = USBD_STATE_DEFAULT;
    hUsbDeviceHS.pClassData = NULL;
    hUsbDeviceHS.pClassDataCmsit[0] = NULL;
}

static void configure()
{
    memset(&cdc, 0, sizeof(cdc));
    hUsbDeviceHS.pClassData = &cdc;
    hUsbDeviceHS.pClassDataCmsit[0] = &cdc;
    hUsbDeviceHS.dev_speed = USBD_SPEED_FULL;
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    require(USBD_Interface_fops_HS.Init() == USBD_OK, "CDC Init");
}

extern "C" uint32_t NVIC_GetEnableIRQ(int irq)
{
    require(irq == OTG_HS_IRQn, "unexpected IRQ");
    if (usb_interrupt_enabled && disconnect_before_commit)
    {
        disconnect_before_commit = false;
        disconnect();
    }
    return usb_interrupt_enabled;
}

extern "C" void NVIC_DisableIRQ(int irq)
{
    require(irq == OTG_HS_IRQn, "unexpected disabled IRQ");
    usb_interrupt_enabled = false;
}

extern "C" void NVIC_EnableIRQ(int irq)
{
    require(irq == OTG_HS_IRQn, "unexpected enabled IRQ");
    usb_interrupt_enabled = true;
}

extern "C" USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *, uint8_t,
                                              uint8_t *data, uint32_t length)
{
    require(!usb_interrupt_enabled && interrupt_mask == 0, "endpoint submission mask");
    require(data == USB0_Manage_Object.Tx_Buffer && length == USB_BUFFER_SIZE, "endpoint ownership");
    submissions++;
    return USBD_OK;
}

extern "C" USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *, uint8_t,
                                                    uint8_t *data, uint32_t size)
{
    require(size == CDC_DATA_FS_OUT_PACKET_SIZE, "full-speed endpoint size");
    out_buffer = data;
    return USBD_OK;
}

static void receive(uint8_t *data, uint16_t size)
{
    require(data != out_buffer, "consumer still owns active endpoint buffer");
    received_buffer = data;
    received_size = size;
}

int main()
{
    // 模拟冷启动未清零的 .dma_buffer 随机脏数据，确认 USB_Init(nullptr) 清除野回调指针。
    memset(&USB0_Manage_Object, 0xAA, sizeof(USB0_Manage_Object));
    USB_Init(nullptr);
    configure();
    uint32_t probe_len = 4;
    require(USBD_Interface_fops_HS.Receive(cdc.RxBuffer, &probe_len) == USBD_OK,
            "cold-boot null callback RX safely ignored after USB_Init(nullptr)");
    disconnect();

    uint8_t frame[USB_BUFFER_SIZE] = {};
    USB_Init(receive);
    require(USB_Transmit_Data(frame, sizeof(frame)) == USBD_FAIL, "disconnected endpoint");
    for (unsigned cycle = 1; cycle <= 3; cycle++)
    {
        configure();
        require(cdc.RxBuffer == UserRxBufferHS, "reconnection selected initial buffer");
        uint32_t size = 5;
        require(USBD_Interface_fops_HS.Receive(cdc.RxBuffer, &size) == USBD_OK, "receive callback");
        require(received_buffer == UserRxBufferHS && received_size == size, "received buffer identity");
        received_buffer = NULL;
        USB_ReceiveCallback(UserRxBufferHS, USB_BUFFER_SIZE + 1);
        require(received_buffer == NULL && out_buffer == UserRxBufferHS, "oversize rejected and rearmed");
        require(USB_Transmit_Data(frame, 0) == USBD_FAIL, "empty TX");
        require(USB_Transmit_Data(frame, USB_BUFFER_SIZE + 1) == USBD_FAIL, "oversized TX");
        frame[0] = (uint8_t)cycle;
        require(USB_Transmit_Data(frame, sizeof(frame)) == USBD_OK, "first TX");
        frame[0] = 0;
        require(USB_Transmit_Data(frame, sizeof(frame)) == USBD_BUSY, "busy TX");
        require(cdc.TxBuffer[0] == cycle && submissions == cycle, "in-flight bytes preserved");
        disconnect();
    }
    configure();
    disconnect_before_commit = true;
    require(USB_Transmit_Data(frame, sizeof(frame)) == USBD_FAIL, "commit observed disconnect");
    require(usb_interrupt_enabled && interrupt_mask == 0, "restored masks after disconnect");
    configure();
    usb_interrupt_enabled = false;
    require(USB_Transmit_Data(frame, sizeof(frame)) == USBD_OK, "TX after reconnection");
    require(!usb_interrupt_enabled && interrupt_mask == 0 && submissions == 4, "restored disabled IRQ");
    puts("Verified three reconnect cycles, CDC backpressure, length bounds and IRQ mask restoration.");
    return 0;
}
