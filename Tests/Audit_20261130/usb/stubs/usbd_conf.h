#ifndef AUDIT_USB_CONF_H
#define AUDIT_USB_CONF_H
#include "stm32h7xx_hal.h"
#include <stdlib.h>
#include <string.h>
#define __packed __attribute__((packed))
#define __PACKED __attribute__((packed))
#define __ALIGN_BEGIN
#define __ALIGN_END __attribute__((aligned(4)))
#define __IO volatile
#define USBD_malloc malloc
#define USBD_free free
#define USBD_memset memset
#endif
