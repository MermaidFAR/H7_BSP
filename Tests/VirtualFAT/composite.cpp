/** @file composite.cpp @author zzm @brief Drive real CherryUSB through a mock device controller. */
#include "bsp_usb.h"
#include "erictool.h"
#include "core/usbd_core.h"
#include "usbd_msc.h"
#include <cassert>
#include <string>

extern "C" void USB_MSC_Poll(void);
volatile bool init_finished = true;
uint32_t Test_IPSR;
static uint8_t *Rx[7];
static uint32_t Limit[7];
static std::string Tx[7];
static unsigned Stall;
static std::string CDC, CLI, Win;
static void CDC_Rx(uint8_t *p, uint16_t n) { CDC.append((char *)p, n); }
static void CLI_Rx(uint8_t *p, uint16_t n) { CLI.append((char *)p, n); }
static void Win_Rx(uint8_t *p, uint16_t n) { Win.append((char *)p, n); Win += '|'; }

extern "C" {
int usb_dc_init(uint8_t) { return 0; }
int usb_dc_deinit(uint8_t) { return 0; }
int usbd_set_address(uint8_t, uint8_t) { return 0; }
int usbd_set_remote_wakeup(uint8_t) { return 0; }
uint8_t usbd_get_port_speed(uint8_t) { return USB_SPEED_FULL; }
int usbd_ep_open(uint8_t, const usb_endpoint_descriptor *) { return 0; }
int usbd_ep_close(uint8_t, uint8_t) { return 0; }
int usbd_ep_set_stall(uint8_t, uint8_t ep) { Stall = ep; return 0; }
int usbd_ep_clear_stall(uint8_t, uint8_t) { Stall = 0; return 0; }
int usbd_ep_is_stalled(uint8_t, uint8_t ep, uint8_t *out) { *out = Stall == ep; return 0; }
int usbd_ep_start_write(uint8_t, uint8_t ep, const uint8_t *p, uint32_t length)
{
    assert((uintptr_t)p % 32 == 0 && ep >= 128 && ep < 135);
    Tx[ep - 128].assign(p ? (const char *)p : "", length);
    return 0;
}
int usbd_ep_start_read(uint8_t, uint8_t ep, uint8_t *p, uint32_t length)
{
    assert((uintptr_t)p % 32 == 0 && ep < 7);
    Rx[ep] = p;
    Limit[ep] = length;
    return 0;
}
}

static void Out(unsigned ep, const void *bytes, uint32_t length)
{
    assert(Rx[ep] && length <= Limit[ep]);
    memcpy(Rx[ep], bytes, length);
    Rx[ep] = nullptr;
    Test_IPSR = 1;
    usbd_event_ep_out_complete_handler(0, ep, length);
    Test_IPSR = 0;
}
static void In(unsigned ep)
{
    Test_IPSR = 1;
    usbd_event_ep_in_complete_handler(0, ep | 128, Tx[ep].size());
    Test_IPSR = 0;
}
static void Setup(uint8_t type, uint8_t cmd, uint16_t value, uint16_t index, uint16_t length)
{
    usb_setup_packet req = {type, cmd, value, index, length};
    usbd_event_ep0_setup_complete_handler(0, (uint8_t *)&req);
    assert(!Stall);
    In(0);
    if (length)
        usbd_event_ep_out_complete_handler(0, 0, 0);
}
static void Command(uint8_t code, uint32_t length, uint32_t lba = 0)
{
    CBW cbw = {};
    cbw.dSignature = MSC_CBW_Signature;
    cbw.dTag = 42;
    cbw.dDataLength = length;
    cbw.bmFlags = code == 0x2a ? 0 : 128;
    cbw.bCBLength = length >= 512 ? 10 : 6;
    cbw.CB[0] = code;
    cbw.CB[4] = length == 18 ? 18 : (uint8_t)(lba >> 8);
    cbw.CB[5] = (uint8_t)lba;
    cbw.CB[8] = length / 512;
    Tx[6].clear();
    Out(6, &cbw, sizeof(cbw));
}
static void Status(bool success)
{
    CSW csw;
    assert(Tx[6].size() == sizeof(csw));
    memcpy(&csw, Tx[6].data(), sizeof(csw));
    assert(csw.dTag == 42 && csw.dSignature == MSC_CSW_Signature && csw.bStatus == !success);
    In(6);
}
static void Sense(unsigned key, unsigned asc)
{
    Command(3, 18);
    assert(Tx[6].size() == 18 && (unsigned)Tx[6][2] == key && (unsigned)Tx[6][12] == asc);
    In(6);
    Status(true);
}
void Check_USB(bool mounted)
{
    if (!mounted)
    {
        USB_Init(CDC_Rx);
        USB_CLI_Set_Rx_Callback(CLI_Rx);
        USB_WinUSB_Set_Rx_Callback(Win_Rx);
        USB_Device_Start();
        usbd_event_reset_handler(0);
        assert(!USB_Is_Configured());
        Setup(128, 6, 0x0100, 0, 18);
        assert(Tx[0].size() == 18 && (uint8_t)Tx[0][4] == 0xef);
        Setup(128, 6, 0x0200, 0, 255);
        const uint8_t *cfg = (const uint8_t *)Tx[0].data();
        assert(Tx[0].size() == 187 && cfg[2] == 187 && cfg[4] == 6);
        unsigned iad = 0, itf = 0, ep = 0;
        const uint8_t addresses[] = {0x82, 1, 0x81, 0x84, 3, 0x83, 5, 0x85, 6, 0x86};
        for (unsigned i = 0; i < 187; i += cfg[i])
        {
            assert(cfg[i] && i + cfg[i] <= 187);
            if (cfg[i+1] == 11) assert(cfg[i+2] == iad++ * 2 && cfg[i+3] == 2);
            if (cfg[i+1] == 4) assert(cfg[i+2] == itf++);
            if (cfg[i+1] == 5)
            {
                assert(ep < 10 && cfg[i+2] == addresses[ep++]);
                assert(cfg[i+4] == (cfg[i+3] == 3 ? 8 : 64));
            }
        }
        assert(iad == 2 && itf == 6 && ep == 10);
        Setup(128, 6, 0x0f00, 0, 255);
        assert(Tx[0].size() == 33 && (uint8_t)Tx[0][29] == 178);
        Setup(0xc0, Tx[0][31], 0, 7, 178);
        assert(Tx[0].size() == 178 && Tx[0][22] == 4 && Tx[0].substr(30, 6) == "WINUSB");
        Setup(0, 9, 1, 0, 0);
        assert(USB_Is_Configured());
        Out(1, "v:2#", 4);
        Out(3, "help", 4);
        Out(5, "\3", 1);
        Out(5, "\0abc\1\0x", 7);
        assert(CDC == "v:2#" && CLI == "help" && Win == "abc|x|");
        uint8_t data[64] = {1};
        assert(USB_Transmit_Data(data, 64) == USBD_OK && USB_Transmit_Data(data, 1) == USBD_BUSY);
        assert(USB_CLI_Transmit_Data(data, 2) == USBD_OK && USB_WinUSB_Transmit_Data(data, 4) == USBD_OK);
        assert(Tx[1].size() == 64 && Tx[3].size() == 2 && Tx[5] == std::string("\4\0\1\0\0\0", 6));
        In(1);
        assert(Tx[1].empty() && USB_Transmit_Data(data, 1) == USBD_BUSY);
        In(1);
        assert(USB_Transmit_Data(data, 1) == USBD_OK);
        In(1);
        In(5);
        USB_Init(EricTool_USB_Receive);
        static const char *names[] = {"gain"};
        EricTool_USB.Init(1, names);
        Out(1, "gain:-", 6);
        Out(1, "2.5#", 4);
        assert(EricTool_USB.Get_Variable_Index() == 0 && EricTool_USB.Get_Variable_Value() == -2.5f);
        static float value = 1.0f;
        const volatile float *channels[] = {&value};
        EricTool_USB.Set_Data(channels, 1);
        const std::string expected("\0\0\x80\x3f\0\0\x80\x7f", 8);
        assert(EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback() == USBD_OK && Tx[1] == expected);
        EricTool_USB.Set_Transport(ERICTOOL_USB_TRANSPORT_WINUSB);
        assert(EricTool_USB.TIM_1ms_Write_PeriodElapsedCallback() == USBD_OK);
        assert(Tx[5] == std::string("\10\0", 2) + expected);
    }
    Command(0, 0);
    Status(mounted);
    if (!mounted)
    {
        Sense(2, 0x3a);
        Command(0x28, 512, 68);
        assert(Stall == 0x86);
        usbd_ep_clear_stall(0, 0x86);
        Status(false);
        Sense(2, 0x3a);
    }
    Command(0x2a, 512);
    assert(Stall == 6);
    usbd_ep_clear_stall(0, 6);
    Status(false);
    Sense(7, 0x27);
    if (mounted)
    {
        Command(0x25, 8);
        assert(Tx[6] == std::string("\0\0\x80\xe3\0\0\2\0", 8));
        In(6);
        Status(true);
        Command(0x28, 512, 68);
        Test_IPSR = 1;
        USB_MSC_Poll();
        assert(Tx[6].empty());
        Test_IPSR = 0;
        USB_MSC_Poll();
        assert(Tx[6].size() == 512 && Tx[6].find("TSL0") != std::string::npos);
        In(6);
        Status(true);
        Command(0x28, 1024);
        assert(Tx[6].empty());
        USB_MSC_Poll();
        assert(Tx[6].size() == 512 && Tx[6].substr(54, 5) == "FAT16");
        In(6);
        USB_MSC_Poll();
        assert(Tx[6].size() == 512 && (uint8_t)Tx[6][0] == 0xf8);
        In(6);
        Status(true);
    }
}
