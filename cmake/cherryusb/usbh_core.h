/** @file usbh_core.h @author zzm
 * Device-only vendor trim omits this unconditional include in usb_glue_st.c.
 * CUSTOM_PARAM skips the glue's HAL include as well.
 */
#ifndef USBH_CORE_H
#define USBH_CORE_H
#include "stm32h7xx_hal.h"
#ifdef HAL_HCD_MODULE_ENABLED
#error "Host mode requires the full CherryUSB host stack"
#endif
#endif
