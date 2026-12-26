/**
 * @file bsp_ospi.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 仿照SCUT-Robotlab改写的OSPI通信初始化与配置流程
 * @version 0.1
 * @date 2023-08-29 0.1 新建文档
 * @date 2026-06-01 0.2 迁移至 H7_BSP: 改 bsp_ 命名、HAL 回调加 extern "C"、缓冲入 .dma_buffer
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_ospi.h"
#include "sys_critical.h"

/* Private macros ------------------------------------------------------------*/

#define OSPI_COMMAND_TIMEOUT 1

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

__attribute__((section(".dma_buffer"), aligned(32)))
Struct_OSPI_Manage_Object OSPI1_Manage_Object = {};

__attribute__((section(".dma_buffer"), aligned(32)))
Struct_OSPI_Manage_Object OSPI2_Manage_Object = {};

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

static Struct_OSPI_Manage_Object *OSPI_Get_Manage_Object(OSPI_HandleTypeDef *hospi)
{
    if (hospi == nullptr)
    {
        return nullptr;
    }
    if (hospi->Instance == OCTOSPI1)
    {
        return &OSPI1_Manage_Object;
    }
    if (hospi->Instance == OCTOSPI2)
    {
        return &OSPI2_Manage_Object;
    }
    return nullptr;
}

/**
 * @brief 初始化OSPI
 *
 * @param hospi OSPI编号
 * @param Auto_Polling_Callback_Function 自动轮询完成回调函数
 * @param Rx_Callback_Function 接收完成回调函数
 * @param Tx_Callback_Function 发送完成回调函数
 */
void OSPI_Init(OSPI_HandleTypeDef *hospi, OSPI_Status_Match_Callback Auto_Polling_Callback_Function, OSPI_Rx_Callback Rx_Callback_Function, OSPI_Tx_Callback Tx_Callback_Function)
{
    Struct_OSPI_Manage_Object *manage = OSPI_Get_Manage_Object(hospi);
    if (manage == nullptr)
    {
        return;
    }
    memset(manage, 0, sizeof(*manage));
    manage->OSPI_Handler = hospi;
    manage->Status_Match_Callback_Function = Auto_Polling_Callback_Function;
    manage->Rx_Callback_Function = Rx_Callback_Function;
    manage->Tx_Callback_Function = Tx_Callback_Function;
    HAL_OSPI_SetTimeout(hospi, OSPI_COMMAND_TIMEOUT);
}

/**
 * @brief 停止本通道并重建 OCTOSPI2 和 MDMA，保留管理对象及回调
 * @author zzm
 * @param hospi OCTOSPI2 句柄
 * @return 控制器和 MDMA 均就绪且命令超时已恢复时返回 true
 */
bool OSPI2_Recover(OSPI_HandleTypeDef *hospi)
{
    if (__get_IPSR() != 0U || hospi == nullptr || hospi->Instance != OCTOSPI2 ||
        hospi->hmdma == nullptr || hospi->hmdma->Instance == nullptr)
        return false;

    MDMA_HandleTypeDef *dma = hospi->hmdma;
    const uint32_t primask = SYS_Enter_Critical();
    __HAL_OSPI_DISABLE_IT(hospi, HAL_OSPI_IT_TO | HAL_OSPI_IT_SM | HAL_OSPI_IT_FT |
                                HAL_OSPI_IT_TC | HAL_OSPI_IT_TE);
    CLEAR_BIT(hospi->Instance->CR, OCTOSPI_CR_DMAEN);
    __HAL_MDMA_DISABLE_IT(dma, MDMA_IT_TE | MDMA_IT_CTC | MDMA_IT_BT | MDMA_IT_BRT | MDMA_IT_BFTC);
    __HAL_MDMA_DISABLE(dma);
    SYS_Exit_Critical(primask);

    // MDMA 共用 IRQ，只停本通道。尚有在途请求时保持隔离，禁止重用缓冲区。
    if ((dma->Instance->CCR & MDMA_CCR_EN) != 0U || __HAL_MDMA_GET_FLAG(dma, MDMA_FLAG_CRQA) != 0U)
        return false;

    // HAL_OSPI_Init 只在 RESET 状态重配。板级 MSP 同步反初始化和重建 MDMA。
    if (HAL_OSPI_DeInit(hospi) != HAL_OK)
        return false;
    __HAL_RCC_OSPI2_FORCE_RESET();
    __HAL_RCC_OSPI2_RELEASE_RESET();
    HAL_NVIC_ClearPendingIRQ(OCTOSPI2_IRQn);
    return HAL_OSPI_Init(hospi) == HAL_OK &&
           HAL_OSPI_GetState(hospi) == HAL_OSPI_STATE_READY &&
           dma->State == HAL_MDMA_STATE_READY &&
           HAL_OSPI_SetTimeout(hospi, OSPI_COMMAND_TIMEOUT) == HAL_OK;
}

/**
 * @brief 自动轮询
 *
 */
HAL_StatusTypeDef OSPI_Auto_Polling(OSPI_HandleTypeDef *hospi, OSPI_AutoPollingTypeDef *Config)
{
    if (OSPI_Get_Manage_Object(hospi) == nullptr || Config == nullptr)
    {
        return HAL_ERROR;
    }
    return HAL_OSPI_AutoPolling_IT(hospi, Config);
}

/**
 * @brief 发送指令
 *
 * @param hospi OSPI编号
 */
HAL_StatusTypeDef OSPI_Command(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command)
{
    if (OSPI_Get_Manage_Object(hospi) == nullptr || Command == nullptr)
    {
        return HAL_ERROR;
    }
    return HAL_OSPI_Command(hospi, Command, OSPI_COMMAND_TIMEOUT);
}

/**
 * @brief 发送数据
 *
 * @param hospi OSPI编号
 */
HAL_StatusTypeDef OSPI_Command_Transmit_Data(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command)
{
    Struct_OSPI_Manage_Object *manage = OSPI_Get_Manage_Object(hospi);
    if (manage == nullptr || Command == nullptr || Command->DataMode == HAL_OSPI_DATA_NONE ||
        Command->NbData == 0 || Command->NbData > OSPI_BUFFER_SIZE)
    {
        return HAL_ERROR;
    }
    HAL_StatusTypeDef status = HAL_OSPI_Command(hospi, Command, OSPI_COMMAND_TIMEOUT);
    if (status != HAL_OK)
    {
        return status;
    }
    return HAL_OSPI_Transmit_DMA(hospi, manage->Tx_Buffer);
}

/**
 * @brief 接收数据
 *
 * @param hospi OSPI编号
 */
HAL_StatusTypeDef OSPI_Command_Receive_Data(OSPI_HandleTypeDef *hospi, OSPI_RegularCmdTypeDef *Command)
{
    Struct_OSPI_Manage_Object *manage = OSPI_Get_Manage_Object(hospi);
    if (manage == nullptr || Command == nullptr || Command->DataMode == HAL_OSPI_DATA_NONE ||
        Command->NbData == 0 || Command->NbData > OSPI_BUFFER_SIZE)
    {
        return HAL_ERROR;
    }
    HAL_StatusTypeDef status = HAL_OSPI_Command(hospi, Command, OSPI_COMMAND_TIMEOUT);
    if (status != HAL_OK)
    {
        return status;
    }
    return HAL_OSPI_Receive_DMA(hospi, manage->Rx_Buffer);
}

/**
 * @brief HAL库OSPI自动轮询回调函数
 *
 */
extern "C" void HAL_OSPI_StatusMatchCallback(OSPI_HandleTypeDef *hospi)
{
    Struct_OSPI_Manage_Object *manage = OSPI_Get_Manage_Object(hospi);
    if (manage == nullptr)
    {
        return;
    }

    manage->Auto_Polling_Timestamp = SYS_Timestamp.Get_Current_Timestamp();
    if (manage->Status_Match_Callback_Function != nullptr)
    {
        manage->Status_Match_Callback_Function();
    }
}

/**
 * @brief HAL库OSPI接收回调函数
 *
 * @param hospi OSPI编号
 */
extern "C" void HAL_OSPI_RxCpltCallback(OSPI_HandleTypeDef *hospi)
{
    Struct_OSPI_Manage_Object *manage = OSPI_Get_Manage_Object(hospi);
    if (manage == nullptr)
    {
        return;
    }

    manage->Rx_Timestamp = SYS_Timestamp.Get_Current_Timestamp();
    if (manage->Rx_Callback_Function != nullptr)
    {
        manage->Rx_Callback_Function(manage->Rx_Buffer);
    }
}

/**
 * @brief HAL库OSPI发送回调函数
 *
 * @param hospi OSPI编号
 */
extern "C" void HAL_OSPI_TxCpltCallback(OSPI_HandleTypeDef *hospi)
{
    Struct_OSPI_Manage_Object *manage = OSPI_Get_Manage_Object(hospi);
    if (manage != nullptr && manage->Tx_Callback_Function != nullptr)
    {
        manage->Tx_Callback_Function(manage->Tx_Buffer);
    }
}

extern "C" void HAL_OSPI_ErrorCallback(OSPI_HandleTypeDef *hospi)
{
    Struct_OSPI_Manage_Object *manage = OSPI_Get_Manage_Object(hospi);
    if (manage != nullptr)
        manage->Fault_Sequence++;
}

extern "C" void HAL_OSPI_AbortCpltCallback(OSPI_HandleTypeDef *hospi)
{
    HAL_OSPI_ErrorCallback(hospi);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
