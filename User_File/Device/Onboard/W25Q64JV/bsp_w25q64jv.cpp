/**
 * @file bsp_w25q64jv.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief W25Q64JV 外部 Flash 器件层驱动
 * @version 0.1
 * @date 2025-10-15 0.1 新建文档
 * @date 2026-06-02 0.2 迁移至 H7_BSP: 改短名 include
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_w25q64jv.h"
#include "sys_critical.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Class_W25Q64JV BSP_W25Q64JV;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化 W25Q64JV，有限次读取 JEDEC ID，失败返回 false
 *
 * @param flash_mode 工作模式（Normal / MemoryMapped）
 */
bool Class_W25Q64JV::Init(Enum_W25Q64JV_Mode flash_mode)
{
    const uint32_t mask = SYS_Enter_Critical();
    if (Sequence_Owner != nullptr)
    {
        SYS_Exit_Critical(mask);
        return false;
    }
    Initialized = false;
    SYS_Exit_Critical(mask);
    Write_Enable_Owner = nullptr;
    Busy_Flag = false;
    Auto_Polling_Pending = false;
    Write_Enable_Activated_Flag = false;
    OSPI_Manage_Object = &OSPI2_Manage_Object;
    Flash_Mode = flash_mode;
    Recovery_State = RECOVERY_NONE;
    Last_Fault_Sequence = OSPI_Manage_Object->Fault_Sequence;

    OSPI_HandleTypeDef *hospi = OSPI_Manage_Object->OSPI_Handler;
    if (hospi == nullptr)
    {
        return false;
    }

    // JEDEC ID 只有 3 字节，用阻塞收包等待实际完成，启动阶段无需 DMA 回调。
    Command = COMMAND_DEFAULT_CONFIG;
    Command.DataMode = HAL_OSPI_DATA_1_LINE;
    Command.NbData = 3;
    bool id_valid = false;
    for (uint8_t attempt = 0; attempt < 5 && !id_valid; attempt++)
    {
        if (HAL_OSPI_GetState(hospi) == HAL_OSPI_STATE_ERROR && !OSPI2_Recover(hospi))
            return false;
        uint8_t id[3];
        id_valid = OSPI_Command(hospi, &Command) == HAL_OK &&
                   HAL_OSPI_Receive(hospi, id, hospi->Timeout) == HAL_OK &&
                   id[0] == 0xef && id[1] == 0x40 && id[2] == 0x17;
    }
    if (!id_valid)
    {
        return false;
    }

    if (flash_mode == W25Q64JV_Mode_MemoryMapped)
    {
        // 配置内存映射模式（Quad I/O 快速读）
        Command = COMMAND_DEFAULT_CONFIG;
        Command.Instruction = W25Q64JV_Command_FAST_READ_QUAD_IO;
        Command.AddressMode = HAL_OSPI_ADDRESS_4_LINES;
        Command.DataMode = HAL_OSPI_DATA_4_LINES;
        Command.DummyCycles = 6;
        if (OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command) != HAL_OK)
        {
            return false;
        }

        OSPI_MemoryMappedTypeDef tmp_config = {};
        if (HAL_OSPI_MemoryMapped(OSPI_Manage_Object->OSPI_Handler, &tmp_config) != HAL_OK)
        {
            return false;
        }
    }
    Initialized = true;
    return true;
}

bool Class_W25Q64JV::Claim_Sequence()
{
    const osThreadId_t caller = __get_IPSR() == 0 ? osThreadGetId() : nullptr;
    const uint32_t mask = SYS_Enter_Critical();
    const bool claimed = caller != nullptr && Sequence_Owner == nullptr && Initialized &&
                         Flash_Mode == W25Q64JV_Mode_Normal && !Is_Busy();
    if (claimed)
        Sequence_Owner = caller;
    SYS_Exit_Critical(mask);
    return claimed;
}

void Class_W25Q64JV::Release_Sequence()
{
    const uint32_t mask = SYS_Enter_Critical();
    // 阻塞等待可能先于 WREN 中断超时，迟到的回调不能留下可用授权。
    Write_Enable_Owner = nullptr;
    Write_Enable_Activated_Flag = false;
    Sequence_Owner = nullptr;
    SYS_Exit_Critical(mask);
}

/**
 * @brief 在普通模式下独占写使能和整个 4 KiB 扇区擦除过程
 * @author zzm
 * @param Address 片内按 4096 字节对齐的起始地址
 * @return 写使能确认且擦除后 WIP 清零时返回 true
 * @note 仅在可阻塞任务中调用，超时后后台服务仍可能持有硬件。
 */
bool Class_W25Q64JV::Erase_Sector(uint32_t Address)
{
    if (Address >= W25Q64JV_FLASH_SIZE || (Address & (W25Q64JV_SECTOR_SIZE - 1U)) != 0U ||
        !Claim_Sequence())
    {
        return false;
    }

    const uint32_t error_count = Get_Auto_Polling_Error_Count();
    const bool result = Set_Write_Enable() && Wait_Ready() && Get_Auto_Polling_Error_Count() == error_count &&
                        Set_Sector_Erased(Address) && Wait_Ready(AUTOPOLLING_SECTOR_ERASED_TIMEOUT / 1000U) &&
                        Get_Auto_Polling_Error_Count() == error_count;
    Release_Sequence();
    return result;
}

bool Class_W25Q64JV::Start_Transfer(Enum_W25Q64JV_Command instruction, uint64_t timeout_us)
{
    const osThreadId_t caller = __get_IPSR() == 0 ? osThreadGetId() : nullptr;
    const uint32_t mask = SYS_Enter_Critical();
    const bool wren = instruction == W25Q64JV_Command_WRITE_ENABLE;
    const bool has_wel = Write_Enable_Activated_Flag && Write_Enable_Owner == caller;
    const bool authorized = instruction == W25Q64JV_Command_FAST_READ_QUAD_IO ||
                            (caller != nullptr && (wren || has_wel));
    const bool accepted = authorized && Initialized && Flash_Mode == W25Q64JV_Mode_Normal && !Is_Busy() &&
                          (Sequence_Owner == nullptr || Sequence_Owner == caller);
    if (accepted)
    {
        Write_Enable_Owner = wren ? caller : nullptr;
        Write_Enable_Activated_Flag = false;
        Current_Instruction = instruction;
        Current_Auto_Polling_Timeout = timeout_us;
        Last_Fault_Sequence = OSPI_Manage_Object->Fault_Sequence;
        Busy_Timestamp = SYS_Timestamp.Get_Current_Timestamp();
        Busy_Flag = true;
    }
    SYS_Exit_Critical(mask);
    return accepted;
}

// 在短临界区内撤销写授权，保留缓冲区，硬件操作交给 1 ms 服务。
void Class_W25Q64JV::Begin_Recovery(uint64_t now)
{
    Auto_Polling_Error_Count++;
    Write_Enable_Owner = nullptr;
    Write_Enable_Activated_Flag = false;
    Auto_Polling_Pending = false;
    Busy_Flag = true;
    Busy_Timestamp = now;
    Recovery_State = RECOVERY_DRAINING;
}

bool Class_W25Q64JV::Check_Transfer_Status(HAL_StatusTypeDef status)
{
    if (status == HAL_OK)
        return true;

    const uint32_t mask = SYS_Enter_Critical();
    Begin_Recovery(SYS_Timestamp.Get_Current_Timestamp());
    SYS_Exit_Critical(mask);
    return false;
}

/**
 * @brief 在 RTOS 中启用 Quad 模式（设置 SR2 QE 位）
 *        走标准 DMA + 回调链，调用前确保 RTOS 已启动
 *
 */
void Class_W25Q64JV::Enable_Quad_Mode()
{
    if (!Claim_Sequence())
        return;
    Enable_Quad_Mode_Claimed();
    Release_Sequence();
}

void Class_W25Q64JV::Enable_Quad_Mode_Claimed()
{
    // 发送 66h / 99h 软件复位序列。
    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_ENABLE_RESET;
    Current_Instruction = Command.Instruction;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return;
    }
    Command.Instruction = W25Q64JV_Command_RESET_DEVICE;
    Current_Instruction = Command.Instruction;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return;
    }
    // W25Q64JV 软件复位 tRST 约 30 us。
    Namespace_SYS_Timestamp::Delay_Microsecond(50);

    if (!Set_Write_Enable() || !Wait_Ready() ||
        !Start_Transfer(W25Q64JV_Command_WRITE_STATUS_REGISTER_2, AUTOPOLLING_DEFAULT_TIMEOUT))
    {
        return;
    }

    // 写 SR2 后走与页编程相同的 DMA 完成和 WIP 轮询路径。
    OSPI_Manage_Object->Tx_Buffer[0] = 0x02;

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_WRITE_STATUS_REGISTER_2;
    Command.DataMode = HAL_OSPI_DATA_1_LINE;
    Command.NbData = 1;

    if (!Check_Transfer_Status(OSPI_Command_Transmit_Data(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return;
    }
    Wait_Ready();
}

/**
 * @brief HAL 自动停轮询后完成事务，只有写使能轮询可授予写权限
 *
 */
void Class_W25Q64JV::OSPI_StatusMatchCallback()
{
    if (!Initialized || !Busy_Flag || Recovery_State == RECOVERY_DRAINING ||
        HAL_OSPI_GetState(OSPI_Manage_Object->OSPI_Handler) != HAL_OSPI_STATE_READY ||
        OSPI_Manage_Object->Fault_Sequence != Last_Fault_Sequence)
    {
        return;
    }
    Recovery_State = RECOVERY_NONE;
    Auto_Polling_Pending = false;
    Write_Enable_Activated_Flag = Current_Instruction == W25Q64JV_Command_WRITE_ENABLE &&
                                  Write_Enable_Owner != nullptr;
    Busy_Flag = false;
}

/**
 * @brief OSPI 接收完成回调，登记 WIP 轮询请求
 *
 */
void Class_W25Q64JV::OSPI_RxCallback()
{
    if (Initialized && Busy_Flag && Recovery_State == RECOVERY_NONE)
        Auto_Polling_Pending = true;
}

/**
 * @brief OSPI 发送完成回调，登记 WIP 轮询请求
 *
 */
void Class_W25Q64JV::OSPI_TxCallback()
{
    if (Initialized && Busy_Flag && Recovery_State == RECOVERY_NONE)
        Auto_Polling_Pending = true;
}

/**
 * @brief 1ms 任务服务，续接自动轮询并检测超时
 *
 */
void Class_W25Q64JV::TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback()
{
    if (!Initialized)
        return;

    OSPI_HandleTypeDef *bus = OSPI_Manage_Object->OSPI_Handler;
    uint32_t primask = SYS_Enter_Critical();
    const uint32_t faults = OSPI_Manage_Object->Fault_Sequence;
    const bool failed = faults != Last_Fault_Sequence;
    Last_Fault_Sequence = faults;
    if (!Busy_Flag)
    {
        SYS_Exit_Critical(primask);
        return;
    }
    const uint64_t now = SYS_Timestamp.Get_Current_Timestamp();
    if (Recovery_State != RECOVERY_DRAINING &&
        (failed || now - Busy_Timestamp > Current_Auto_Polling_Timeout))
    {
        if (Recovery_State == RECOVERY_WAIT_FLASH)
        {
            Initialized = false;
            SYS_Exit_Critical(primask);
            if (HAL_OSPI_GetState(bus) == HAL_OSPI_STATE_BUSY_AUTO_POLLING)
                HAL_OSPI_Abort_IT(bus);
            return;
        }
        Begin_Recovery(now);
    }
    const bool draining = Recovery_State == RECOVERY_DRAINING;
    const bool expired = draining && now - Busy_Timestamp >= AUTOPOLLING_DEFAULT_TIMEOUT;
    const bool pending = Auto_Polling_Pending;
    Auto_Polling_Pending = false;
    SYS_Exit_Critical(primask);

    if (!draining)
    {
        if (pending)
            Auto_Polling_With_Timeout();
        return;
    }

    const uint32_t state = HAL_OSPI_GetState(bus);
    const bool busy = __HAL_OSPI_GET_FLAG(bus, HAL_OSPI_FLAG_BUSY) != RESET;
    if (state != HAL_OSPI_STATE_READY || busy)
    {
        if (!expired)
        {
            if (state == HAL_OSPI_STATE_ABORT || state == HAL_OSPI_STATE_READY ||
                (state == HAL_OSPI_STATE_ERROR && busy))
                return;
            if (state != HAL_OSPI_STATE_ERROR && HAL_OSPI_Abort_IT(bus) == HAL_OK)
                return;
        }

        // ERROR 不接受 Abort_IT。中止完成中断丢失时也只在期限后重建一次。
        if (!OSPI2_Recover(bus))
        {
            Initialized = false;
            return;
        }
    }

    // 单纯读取未改变 Flash。写擦中止后，还须等芯片本身退出忙状态。
    if (Current_Instruction == W25Q64JV_Command_FAST_READ_QUAD_IO)
    {
        Recovery_State = RECOVERY_NONE;
        Busy_Flag = false;
        return;
    }
    Last_Fault_Sequence = OSPI_Manage_Object->Fault_Sequence;
    Current_Instruction = W25Q64JV_Command_READ_STATUS_REGISTER_1;
    if (Current_Auto_Polling_Timeout < AUTOPOLLING_DEFAULT_TIMEOUT)
        Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    Recovery_State = RECOVERY_WAIT_FLASH;
    Auto_Polling_With_Timeout();
}

/**
 * @brief WREN 检查 WEL 和 WIP，其余命令及错误恢复只等待 WIP 清零
 *
 */
bool Class_W25Q64JV::Auto_Polling_With_Timeout()
{
    Busy_Timestamp = SYS_Timestamp.Get_Current_Timestamp();
    OSPI_Manage_Object->Auto_Polling_Timestamp = Busy_Timestamp;

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_READ_STATUS_REGISTER_1;
    Command.DataMode = HAL_OSPI_DATA_1_LINE;
    Command.NbData = 1;
    OSPI_AutoPollingTypeDef cfg = AUTO_POLLING_DEFAULT_CONFIG;
    if (Current_Instruction == W25Q64JV_Command_WRITE_ENABLE)
    {
        cfg.Mask = 0x03U;
        cfg.Match = 0x02U;
    }
    OSPI_HandleTypeDef *bus = OSPI_Manage_Object->OSPI_Handler;
    HAL_StatusTypeDef status = OSPI_Command(bus, &Command);
    if (status == HAL_OK)
        status = OSPI_Auto_Polling(bus, &cfg);
    if (status != HAL_OK && Recovery_State == RECOVERY_WAIT_FLASH)
    {
        Initialized = false;
        return false;
    }
    return Check_Transfer_Status(status);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
