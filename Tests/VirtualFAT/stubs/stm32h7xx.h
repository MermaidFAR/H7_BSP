#ifndef TEST_STM32H7XX_H
#define TEST_STM32H7XX_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
extern uint32_t Test_IPSR;
#ifdef __cplusplus
}
#endif
#define __get_IPSR() Test_IPSR
#define OTG_HS_IRQn 77
#define NVIC_DisableIRQ(n) ((void) (n))
#define NVIC_EnableIRQ(n) ((void) (n))
#endif
