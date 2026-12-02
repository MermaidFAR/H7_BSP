#pragma once
#include "stm32h7xx_hal.h"

extern OCTOSPI_TypeDef test_octospi;
#undef OCTOSPI2
#define OCTOSPI2 (&test_octospi)

extern uint32_t test_exception_number;
#define __get_IPSR() (test_exception_number)
