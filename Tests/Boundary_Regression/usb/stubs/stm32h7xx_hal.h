#ifndef AUDIT_USB_HAL_H
#define AUDIT_USB_HAL_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { OTG_HS_IRQn = 77 };
uint32_t NVIC_GetEnableIRQ(int irq);
void NVIC_DisableIRQ(int irq);
void NVIC_EnableIRQ(int irq);
#ifdef __cplusplus
}
#endif
#define __STATIC_INLINE static inline
__STATIC_INLINE void __DSB(void) {}
__STATIC_INLINE void __ISB(void) {}
typedef struct { uint32_t maxpacket; } Audit_USB_Endpoint;
typedef struct { Audit_USB_Endpoint IN_ep[16]; } PCD_HandleTypeDef;
#define UNUSED(x) ((void)(x))
#endif
