#pragma once
#include "stm32h7xx_hal.h"

extern OCTOSPI_TypeDef test_octospi;
#undef OCTOSPI2
#define OCTOSPI2 (&test_octospi)

void test_ospi_reset(void);
#undef __HAL_RCC_OSPI2_FORCE_RESET
#undef __HAL_RCC_OSPI2_RELEASE_RESET
#define __HAL_RCC_OSPI2_FORCE_RESET() test_ospi_reset()
#define __HAL_RCC_OSPI2_RELEASE_RESET() ((void) 0)

extern uint32_t test_exception_number;
#define __get_IPSR() (test_exception_number)
