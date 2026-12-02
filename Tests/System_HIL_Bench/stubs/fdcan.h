#ifndef HIL_FDCAN_H
#define HIL_FDCAN_H

#include "stm32h7xx.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct
{
    uint32_t PSR, CCCR, TXBAR, TXBRP, TXBCR;
} FDCAN_GlobalTypeDef;
typedef struct
{
    FDCAN_GlobalTypeDef *Instance;
} FDCAN_HandleTypeDef;
typedef struct
{
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;
typedef struct
{
    uint32_t Identifier, IdType, RxFrameType, DataLength, FDFormat;
} FDCAN_RxHeaderTypeDef;
typedef struct
{
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;

#define FDCAN_STANDARD_ID 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_NO_TX_EVENTS 0U
#define FDCAN_FILTER_MASK 2U
#define FDCAN_FILTER_TO_RXFIFO0 1U
#define FDCAN_REJECT 2U
#define FDCAN_REJECT_REMOTE 1U
#define FDCAN_RX_FIFO0 0x40U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 1U
#define FDCAN_PSR_BO (1U << 7)
#define FDCAN_CCCR_INIT 1U

extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *handle, const FDCAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *handle, uint32_t standard,
                                               uint32_t extended, uint32_t remote_standard,
                                               uint32_t remote_extended);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle, uint32_t flags, uint32_t buffers);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *handle,
                                                const FDCAN_TxHeaderTypeDef *header, const uint8_t *data);
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *handle);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *handle, uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo,
                                         FDCAN_RxHeaderTypeDef *header, uint8_t *data);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t flags);
void Error_Handler(void);
#ifdef __cplusplus
}
#endif
#endif
