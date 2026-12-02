#pragma once
#include "main.h"
extern SPI_TypeDef test_spi;
extern DMA_Stream_TypeDef test_tx_stream, test_rx_stream;
#undef SPI2
#define SPI2 (&test_spi)
#undef DMA1_Stream0
#define DMA1_Stream0 (&test_rx_stream)
#undef DMA1_Stream1
#define DMA1_Stream1 (&test_tx_stream)
#define __DMB() __atomic_thread_fence(__ATOMIC_SEQ_CST)

// Register reads made only by the timeout diagnostic snapshot.
extern DMA_TypeDef test_dma_controller;
#undef DMA1
#define DMA1 (&test_dma_controller)
#undef NVIC_GetPendingIRQ
#define NVIC_GetPendingIRQ(irq) 0U
#undef NVIC_GetActive
#define NVIC_GetActive(irq) 0U
