/**
 * @file bsp_w25q64jv.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief W25Q64JV 外部 Flash 器件层驱动
 * @version 0.1
 * @date 2025-10-15 0.1 新建文档
 * @date 2026-06-02 0.2 迁移至 H7_BSP: 改短名 include, 去除多余 HAL include
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_W25Q64JV_H
#define BSP_W25Q64JV_H

/* Includes ------------------------------------------------------------------*/

#include "bsp_ospi.h"
#include "bsp_w25q64jv_register.h"
#include "cmsis_os2.h"

/* Private macros ------------------------------------------------------------*/

#define W25Q64JV_FLASH_SIZE 0x00800000U
#define W25Q64JV_PAGE_SIZE 256U
#define W25Q64JV_SECTOR_SIZE 4096U

/* Private types -------------------------------------------------------------*/

enum Enum_W25Q64JV_Mode
{
    W25Q64JV_Mode_Normal = 0,
    W25Q64JV_Mode_MemoryMapped,
};

/**
 * @brief Specialized, W25Q64JV 外部 Flash 芯片驱动
 *
 */
class Class_W25Q64JV
{
  public:
    // JEDEC ID 最多尝试 5 次；失败后读写接口保持不可用。
    bool Init(Enum_W25Q64JV_Mode flash_mode = W25Q64JV_Mode_Normal);
    bool Is_Initialized() const
    {
        return Initialized;
    }

    void Enable_Quad_Mode();

    inline bool Get_Buffer(uint32_t Address, uint16_t Length);

    inline bool Set_Write_Enable();

    inline bool Set_Sector_Erased(uint32_t Address);

    inline bool Set_Block_Erased_32K(uint32_t Address);

    inline bool Set_Block_Erased_64K(uint32_t Address);

    inline void Set_Chip_Erased();

    inline bool Set_Buffer(const uint8_t *Buffer, uint32_t Address, uint16_t Length);

    bool Is_Ready()
    {
        return Initialized && !Is_Busy();
    }

    uint32_t Get_Auto_Polling_Error_Count()
    {
        return Auto_Polling_Error_Count;
    }

    inline bool Read_Data(void *Dest, uint32_t Address, uint32_t Length);

    inline bool Write_Data(const void *Src, uint32_t Address, uint32_t Length);

    void OSPI_StatusMatchCallback();

    void OSPI_RxCallback();

    void OSPI_TxCallback();

    void TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback();

  protected:
    bool Initialized = false;
    osThreadId_t Sequence_Owner = nullptr;

    bool Claim_Sequence();
    void Release_Sequence();
    bool Start_Transfer();
    bool Read_Claimed(void *Dest, uint32_t Address, uint32_t Length);
    bool Write_Claimed(const void *Src, uint32_t Address, uint32_t Length);
    void Enable_Quad_Mode_Claimed();
    // 绑定的OSPI管理对象
    Struct_OSPI_Manage_Object *OSPI_Manage_Object;
    // Flash工作模式
    Enum_W25Q64JV_Mode Flash_Mode;

    // W25Q64JV默认命令配置（JEDEC ID读取）
    const OSPI_RegularCmdTypeDef COMMAND_DEFAULT_CONFIG = {
        .OperationType = HAL_OSPI_OPTYPE_COMMON_CFG,
        .FlashId = HAL_OSPI_FLASH_ID_1,
        .Instruction = W25Q64JV_Command_JEDEC_ID,
        .InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE,
        .InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS,
        .InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE,
        .Address = 0,
        .AddressMode = HAL_OSPI_ADDRESS_NONE,
        .AddressSize = HAL_OSPI_ADDRESS_24_BITS,
        .AddressDtrMode = HAL_OSPI_ADDRESS_DTR_DISABLE,
        .AlternateBytes = 0,
        .AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE,
        .AlternateBytesSize = 0,
        .AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE,
        .DataMode = HAL_OSPI_DATA_NONE,
        .NbData = 0,
        .DataDtrMode = HAL_OSPI_DATA_DTR_DISABLE,
        .DummyCycles = 0,
        .DQSMode = HAL_OSPI_DQS_DISABLE,
        .SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD,
    };

    // W25Q64JV默认自动轮询配置（轮询 WIP bit = SR1[0]）
    const OSPI_AutoPollingTypeDef AUTO_POLLING_DEFAULT_CONFIG = {
        .Match = 0x00,
        .Mask = 0x01,
        .MatchMode = HAL_OSPI_MATCH_MODE_AND,
        .AutomaticStop = HAL_OSPI_AUTOMATIC_STOP_ENABLE,
        .Interval = 5,
    };

    // 轮询超时时间（微秒）
    const uint64_t AUTOPOLLING_DEFAULT_TIMEOUT = 5000000;          // 5000ms
    const uint64_t AUTOPOLLING_SECTOR_ERASED_TIMEOUT = 800000;     // 800ms (2x tSE_max=400ms)
    const uint64_t AUTOPOLLING_BLOCK_ERASED_32K_TIMEOUT = 1600000; // 1600ms
    const uint64_t AUTOPOLLING_BLOCK_ERASED_64K_TIMEOUT = 2000000; // 2000ms
    const uint64_t AUTOPOLLING_CHIP_ERASED_TIMEOUT = 100000000;    // 100000ms

    // 写使能激活标志
    volatile bool Write_Enable_Activated_Flag = false;
    // 忙标志（发出指令/收发数据后置1，StatusMatch回调中清零）
    volatile bool Busy_Flag = false;
    // 置忙时间戳（微秒）
    volatile uint64_t Busy_Timestamp = 0;

    // 当前命令配置
    OSPI_RegularCmdTypeDef Command = COMMAND_DEFAULT_CONFIG;
    volatile uint32_t Current_Instruction = 0;

    // 当前指令对应的轮询超时
    volatile uint64_t Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    // 传输提交失败及轮询超时错误计数
    volatile uint32_t Auto_Polling_Error_Count = 0;
    volatile bool Auto_Polling_Pending = false;

    enum Enum_Recovery_State
    {
        RECOVERY_NONE,
        RECOVERY_DRAINING,
        RECOVERY_WAIT_FLASH
    };
    volatile Enum_Recovery_State Recovery_State = RECOVERY_NONE;
    uint32_t Last_Fault_Sequence = 0;

    bool Is_Busy() const
    {
        return Busy_Flag;
    }

    bool Check_Transfer_Status(HAL_StatusTypeDef status, bool command_already_issued = false)
    {
        if (status == HAL_OK)
        {
            return true;
        }
        Auto_Polling_Pending = false;
        Write_Enable_Activated_Flag = false;
        Auto_Polling_Error_Count++;
        if (command_already_issued)
            Recovery_State = RECOVERY_DRAINING;
        else
            Busy_Flag = false;
        return false;
    }

    bool Auto_Polling_With_Timeout();

    bool Wait_Ready()
    {
        const uint32_t timeout_ticks = (uint32_t) ((500ULL * osKernelGetTickFreq() + 999ULL) / 1000ULL);
        const uint32_t start_tick = osKernelGetTickCount();
        while (!Is_Ready())
        {
            if (osKernelGetTickCount() - start_tick >= timeout_ticks || osDelay(1U) != osOK)
            {
                return false;
            }
        }
        return true;
    }
};

/* Exported variables ---------------------------------------------------------*/

extern Class_W25Q64JV BSP_W25Q64JV;

/* Exported function prototypes -----------------------------------------------*/

/**
 * @brief 读数据（1-4-4 Quad I/O 快速读）
 *
 * @param Address 起始地址
 * @param Length  读取字节数（≤ OSPI_BUFFER_SIZE）
 */
inline bool Class_W25Q64JV::Get_Buffer(uint32_t Address, uint16_t Length)
{
    if (Length == 0U || Length > OSPI_BUFFER_SIZE ||
        Address >= W25Q64JV_FLASH_SIZE || Length > (W25Q64JV_FLASH_SIZE - Address) || !Start_Transfer())
    {
        return false;
    }

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_FAST_READ_QUAD_IO;
    Command.Address = Address;
    Command.AddressMode = HAL_OSPI_ADDRESS_4_LINES;
    Command.DataMode = HAL_OSPI_DATA_4_LINES;
    Command.DummyCycles = 6;
    Command.NbData = Length;
    Current_Instruction = W25Q64JV_Command_FAST_READ_QUAD_IO;
    Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    return Check_Transfer_Status(OSPI_Command_Receive_Data(OSPI_Manage_Object->OSPI_Handler, &Command));
}

/**
 * @brief 发送写使能指令（06h），后续写/擦操作必须先调用
 *
 */
inline bool Class_W25Q64JV::Set_Write_Enable()
{
    if (!Start_Transfer())
    {
        return false;
    }

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_WRITE_ENABLE;
    Current_Instruction = W25Q64JV_Command_WRITE_ENABLE;
    Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return false;
    }
    return Auto_Polling_With_Timeout();
}

/**
 * @brief 擦除单个 Sector（4KB），地址必须 4096 字节对齐
 *
 */
inline bool Class_W25Q64JV::Set_Sector_Erased(uint32_t Address)
{
    if (!Start_Transfer())
    {
        return false;
    }

    if (!Write_Enable_Activated_Flag)
    {
        Busy_Flag = false;
        return false;
    }

    if ((Address % W25Q64JV_SECTOR_SIZE) != 0U || Address >= W25Q64JV_FLASH_SIZE)
    {
        Busy_Flag = false;
        return false;
    }

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_SECTOR_ERASE;
    Command.Address = Address;
    Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    Current_Instruction = W25Q64JV_Command_SECTOR_ERASE;
    Current_Auto_Polling_Timeout = AUTOPOLLING_SECTOR_ERASED_TIMEOUT;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return false;
    }
    return Auto_Polling_With_Timeout();
}

/**
 * @brief 擦除单个 32K Block，地址必须 32768 字节对齐
 *
 */
inline bool Class_W25Q64JV::Set_Block_Erased_32K(uint32_t Address)
{
    if (Address >= W25Q64JV_FLASH_SIZE || (Address % 32768U) != 0U || !Start_Transfer())
    {
        return false;
    }

    if (!Write_Enable_Activated_Flag)
    {
        Busy_Flag = false;
        return false;
    }

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_BLOCK_ERASE_32K;
    Command.Address = Address;
    Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    Current_Instruction = W25Q64JV_Command_BLOCK_ERASE_32K;
    Current_Auto_Polling_Timeout = AUTOPOLLING_BLOCK_ERASED_32K_TIMEOUT;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return false;
    }
    return Auto_Polling_With_Timeout();
}

/**
 * @brief 擦除单个 64K Block，地址必须 65536 字节对齐
 *
 */
inline bool Class_W25Q64JV::Set_Block_Erased_64K(uint32_t Address)
{
    if (Address >= W25Q64JV_FLASH_SIZE || (Address % 65536U) != 0U || !Start_Transfer())
    {
        return false;
    }

    if (!Write_Enable_Activated_Flag)
    {
        Busy_Flag = false;
        return false;
    }

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_BLOCK_ERASE_64K;
    Command.Address = Address;
    Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    Current_Instruction = W25Q64JV_Command_BLOCK_ERASE_64K;
    Current_Auto_Polling_Timeout = AUTOPOLLING_BLOCK_ERASED_64K_TIMEOUT;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return false;
    }
    return Auto_Polling_With_Timeout();
}

/**
 * @brief 擦除整片 Chip（耗时约 100s）
 *
 */
inline void Class_W25Q64JV::Set_Chip_Erased()
{
    if (!Start_Transfer())
    {
        return;
    }

    if (!Write_Enable_Activated_Flag)
    {
        Busy_Flag = false;
        return;
    }

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_CHIP_ERASE;
    if (!Check_Transfer_Status(OSPI_Command(OSPI_Manage_Object->OSPI_Handler, &Command)))
    {
        return;
    }

    Current_Instruction = W25Q64JV_Command_CHIP_ERASE;
    Current_Auto_Polling_Timeout = AUTOPOLLING_CHIP_ERASED_TIMEOUT;
    Auto_Polling_With_Timeout();
}

/**
 * @brief 页写数据（1-1-4 Quad 页编程）
 *        写前调用 Set_Write_Enable() 并等待就绪。DMA 发送完成后由 1 ms 任务启动 WIP 轮询。
 *
 * @param Buffer  源数据指针
 * @param Address 目标地址（不跨 Page，即 Address%256 + Length ≤ 256）
 * @param Length  写入字节数
 */
inline bool Class_W25Q64JV::Set_Buffer(const uint8_t *Buffer, uint32_t Address, uint16_t Length)
{
    if (Buffer == nullptr || Length == 0U || Length > W25Q64JV_PAGE_SIZE ||
        Address >= W25Q64JV_FLASH_SIZE || Length > (W25Q64JV_FLASH_SIZE - Address) || !Start_Transfer())
    {
        return false;
    }

    if (!Write_Enable_Activated_Flag)
    {
        Busy_Flag = false;
        return false;
    }

    // 不允许跨 Page（256B 边界）写
    if ((Address % W25Q64JV_PAGE_SIZE) + Length > W25Q64JV_PAGE_SIZE)
    {
        Busy_Flag = false;
        return false;
    }

    Command = COMMAND_DEFAULT_CONFIG;
    Command.Instruction = W25Q64JV_Command_QUAD_INPUT_PAGE_PROGRAM;
    Command.Address = Address;
    Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    Command.DataMode = HAL_OSPI_DATA_4_LINES;
    Command.NbData = Length;
    memcpy(OSPI_Manage_Object->Tx_Buffer, Buffer, Length);
    Current_Instruction = W25Q64JV_Command_QUAD_INPUT_PAGE_PROGRAM;
    Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    return Check_Transfer_Status(OSPI_Command_Transmit_Data(OSPI_Manage_Object->OSPI_Handler, &Command));
}

/**
 * @brief 在芯片地址范围内分块读取，等待每块 DMA 和状态轮询完成。
 * @note 在可阻塞的任务中调用。返回 false 时，目标缓冲区可能已收到前几块。
 */
inline bool Class_W25Q64JV::Read_Data(void *Dest, uint32_t Address, uint32_t Length)
{
    if (Length == 0U)
    {
        return true;
    }
    if (Dest == nullptr || Address >= W25Q64JV_FLASH_SIZE ||
        Length > (W25Q64JV_FLASH_SIZE - Address) || !Claim_Sequence())
    {
        return false;
    }
    const bool result = Read_Claimed(Dest, Address, Length);
    Release_Sequence();
    return result;
}

inline bool Class_W25Q64JV::Read_Claimed(void *Dest, uint32_t Address, uint32_t Length)
{
    uint8_t *dst = (uint8_t *) Dest;
    uint32_t addr = Address;
    uint32_t remaining = Length;
    const uint32_t error_count = Get_Auto_Polling_Error_Count();

    while (remaining > 0)
    {
        const uint16_t chunk = (uint16_t) ((remaining > OSPI_BUFFER_SIZE) ? OSPI_BUFFER_SIZE : remaining);

        if (!Get_Buffer(addr, chunk))
        {
            return false;
        }
        if (!Wait_Ready() || Get_Auto_Polling_Error_Count() != error_count)
        {
            return false;
        }

        memcpy(dst, OSPI_Manage_Object->Rx_Buffer, chunk);

        dst += chunk;
        addr += chunk;
        remaining -= chunk;
    }
    return true;
}

/**
 * @brief 在芯片地址范围内分次编程，每页独立执行写使能和完成等待。
 * @note 在可阻塞的任务中调用。扇区擦除由调用方安排，返回 false 时前几页可能已写入。
 */
inline bool Class_W25Q64JV::Write_Data(const void *Src, uint32_t Address, uint32_t Length)
{
    if (Length == 0U)
    {
        return true;
    }
    if (Src == nullptr || Address >= W25Q64JV_FLASH_SIZE ||
        Length > (W25Q64JV_FLASH_SIZE - Address) || !Claim_Sequence())
    {
        return false;
    }
    const bool result = Write_Claimed(Src, Address, Length);
    Release_Sequence();
    return result;
}

inline bool Class_W25Q64JV::Write_Claimed(const void *Src, uint32_t Address, uint32_t Length)
{
    const uint8_t *src = (const uint8_t *) Src;
    uint32_t addr = Address;
    uint32_t remaining = Length;
    const uint32_t error_count = Get_Auto_Polling_Error_Count();

    while (remaining > 0)
    {
        const uint32_t page_remain = W25Q64JV_PAGE_SIZE - (addr % W25Q64JV_PAGE_SIZE);
        const uint16_t chunk = (uint16_t) ((remaining > page_remain) ? page_remain : remaining);

        if (!Set_Write_Enable())
        {
            return false;
        }
        if (!Wait_Ready() || Get_Auto_Polling_Error_Count() != error_count)
        {
            return false;
        }

        if (!Set_Buffer(src, addr, chunk))
        {
            return false;
        }
        if (!Wait_Ready() || Get_Auto_Polling_Error_Count() != error_count)
        {
            return false;
        }

        src += chunk;
        addr += chunk;
        remaining -= chunk;
    }
    return true;
}

#endif /* BSP_W25Q64JV_H */

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
