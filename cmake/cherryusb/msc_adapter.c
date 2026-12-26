/** @file msc_adapter.c @author zzm
 * CherryUSB 1.7.0 has no media-present hook. Keep the BOT state private to
 * this translation unit and intercept valid CBWs before the built-in decoder.
 */
#include "usbd_msc.c"
#include "stm32h7xx.h"

extern bool Sys_Virtual_FAT_Is_Ready(void);
extern bool Sys_Virtual_FAT_Read_Sector(uint32_t lba, uint8_t *buf, uint32_t count);

static void Media_Out(uint8_t bus, uint8_t ep, uint32_t size)
{
    struct usbd_msc_priv *msc = &g_usbd_msc[bus];
    const struct CBW *cbw = &msc->cbw;
    if (msc->stage == MSC_READ_CBW && size == sizeof(*cbw) &&
        cbw->dSignature == MSC_CBW_Signature && cbw->bLUN == 0 &&
        cbw->bCBLength >= 1 && cbw->bCBLength <= 16) {
        uint8_t cmd = cbw->CB[0];
        bool write = cmd == SCSI_CMD_WRITE10 || cmd == SCSI_CMD_WRITE12;
        bool media = cmd == SCSI_CMD_TESTUNITREADY || cmd == SCSI_CMD_READFORMATCAPACITIES ||
                     cmd == SCSI_CMD_READCAPACITY10 || cmd == SCSI_CMD_READCAPACITY16 ||
                     cmd == SCSI_CMD_READ10 || cmd == SCSI_CMD_READ12;
        if (write || (media && !Sys_Virtual_FAT_Is_Ready())) {
            msc->csw.dTag = cbw->dTag;
            msc->csw.dDataResidue = cbw->dDataLength;
            SCSI_SetSenseData(bus, write ? SCSI_KCQWP_COMMANDNOTALLOWED : SCSI_KCQNR_MEDIANOTPRESENT);
            if (cbw->dDataLength) {
                usbd_ep_set_stall(bus, mass_ep_data[bus][(cbw->bmFlags >> 7)].ep_addr);
            }
            usbd_msc_send_csw(bus, CSW_STATUS_CMD_FAILED);
            return;
        }
    }
    mass_storage_bulk_out(bus, ep, size);
}

static bool Registered;

void USB_MSC_Register(struct usbd_interface *intf)
{
    usbd_add_interface(0, usbd_msc_init_intf(0, intf, 6, 0x86));
    usbd_msc_set_readonly(0, true);
    mass_ep_data[0][0].ep_cb = Media_Out;
    usbd_add_endpoint(0, &mass_ep_data[0][0]);
    __atomic_store_n(&Registered, true, __ATOMIC_RELEASE);
}

/* Reset may interrupt a blocking OSPI read. Stage one sector, then only
 * commit to the active BOT transaction if its request is still pending. */
static USB_NOCACHE_RAM_SECTION uint8_t Sector[512];
static bool Read_OK;

void USB_MSC_Poll(void)
{
    struct usbd_msc_priv *msc = &g_usbd_msc[0];
    if (__get_IPSR() || !__atomic_load_n(&Registered, __ATOMIC_ACQUIRE) ||
        msc->event != MSC_DATA_IN || msc->stage != MSC_DATA_IN) {
        return;
    }
    uint32_t lba = msc->start_sector;
    Read_OK = Sys_Virtual_FAT_Read_Sector(lba, Sector, 1);
    NVIC_DisableIRQ(OTG_HS_IRQn);
    if (msc->event == MSC_DATA_IN && msc->stage == MSC_DATA_IN && msc->start_sector == lba) {
        usbd_msc_polling(0);
    }
    NVIC_EnableIRQ(OTG_HS_IRQn);
}

int USB_MSC_Copy_Sector(uint8_t *buffer, uint32_t length)
{
    if (!Read_OK || length != sizeof(Sector)) {
        return -1;
    }
    memcpy(buffer, Sector, length);
    return 0;
}
