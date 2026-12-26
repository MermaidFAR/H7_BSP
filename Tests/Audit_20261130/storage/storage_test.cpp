#include "bsp_w25q64jv.h"
#include <stdio.h>
#include <string.h>

OCTOSPI_TypeDef test_octospi = {};
uint64_t test_time_us;
uint32_t test_exception_number;
unsigned interrupt_mask;
static OSPI_HandleTypeDef handle;
static MDMA_HandleTypeDef dma;
static MDMA_Channel_TypeDef channel;
static OSPI_RegularCmdTypeDef last_command;
static OSPI_AutoPollingTypeDef last_poll;
static uint32_t abort_count;
static uint32_t poll_count;
static uint32_t wren_count;
static uint32_t program_count;
static uint32_t erase_count;
static uint32_t erase_address;
static uint32_t reset_count;
static uint32_t fail_instruction;
static unsigned failures;

void test_ospi_reset()
{
    reset_count++;
    test_octospi = {};
}
void HAL_NVIC_ClearPendingIRQ(IRQn_Type) {}
HAL_StatusTypeDef HAL_OSPI_DeInit(OSPI_HandleTypeDef *bus)
{
    if (interrupt_mask || (bus->hmdma->Instance->CCR & MDMA_CCR_EN) != 0U)
        return HAL_ERROR;
    bus->hmdma->State = HAL_MDMA_STATE_RESET;
    bus->State = HAL_OSPI_STATE_RESET;
    bus->Timeout = 0;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_OSPI_Init(OSPI_HandleTypeDef *bus)
{
    if (interrupt_mask || bus->State != HAL_OSPI_STATE_RESET || bus->hmdma->State != HAL_MDMA_STATE_RESET)
        return HAL_ERROR;
    bus->hmdma->State = HAL_MDMA_STATE_READY;
    bus->State = HAL_OSPI_STATE_READY;
    bus->ErrorCode = HAL_OSPI_ERROR_NONE;
    return HAL_OK;
}

static void check(bool condition, const char *description)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL %s\n", description);
        failures++;
    }
}

// The HAL owns State. Transactions change state on submission, then on the
// simulated interrupt. See stm32h7xx_hal_ospi.c:624-736, 860-929, 2315-2385.
HAL_StatusTypeDef HAL_OSPI_SetTimeout(OSPI_HandleTypeDef *bus, uint32_t timeout)
{
    bus->Timeout = timeout;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Command(OSPI_HandleTypeDef *bus, OSPI_RegularCmdTypeDef *cmd, uint32_t)
{
    check(!interrupt_mask, "HAL command runs outside critical sections");
    if (cmd->Instruction == W25Q64JV_Command_WRITE_ENABLE)
        wren_count++;
    if (cmd->Instruction == W25Q64JV_Command_QUAD_INPUT_PAGE_PROGRAM)
        program_count++;
    if (cmd->Instruction == W25Q64JV_Command_SECTOR_ERASE)
    {
        erase_count++;
        erase_address = cmd->Address;
    }
    if (cmd->Instruction == fail_instruction)
    {
        fail_instruction = 0;
        bus->State = HAL_OSPI_STATE_ERROR;
        bus->ErrorCode = HAL_OSPI_ERROR_TRANSFER;
        return HAL_ERROR;
    }
    if (bus->State != HAL_OSPI_STATE_READY)
    {
        bus->ErrorCode = HAL_OSPI_ERROR_INVALID_SEQUENCE;
        return HAL_ERROR;
    }
    last_command = *cmd;
    bus->ErrorCode = HAL_OSPI_ERROR_NONE;
    if (cmd->DataMode != HAL_OSPI_DATA_NONE)
        bus->State = HAL_OSPI_STATE_CMD_CFG;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Receive(OSPI_HandleTypeDef *bus, uint8_t *dest, uint32_t)
{
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || last_command.Instruction != W25Q64JV_Command_JEDEC_ID)
        return HAL_ERROR;
    const uint8_t id[] = {0xef, 0x40, 0x17};
    memcpy(dest, id, sizeof(id));
    bus->State = HAL_OSPI_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Receive_DMA(OSPI_HandleTypeDef *bus, uint8_t *dest)
{
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || dest != OSPI2_Manage_Object.Rx_Buffer)
        return HAL_ERROR;
    bus->State = HAL_OSPI_STATE_BUSY_RX;
    test_octospi.SR = OCTOSPI_SR_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Transmit_DMA(OSPI_HandleTypeDef *bus, uint8_t *data)
{
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || data != OSPI2_Manage_Object.Tx_Buffer)
        return HAL_ERROR;
    bus->State = HAL_OSPI_STATE_BUSY_TX;
    test_octospi.SR = OCTOSPI_SR_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_AutoPolling_IT(OSPI_HandleTypeDef *bus, OSPI_AutoPollingTypeDef *cfg)
{
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || last_command.Instruction != W25Q64JV_Command_READ_STATUS_REGISTER_1 ||
        cfg->AutomaticStop != HAL_OSPI_AUTOMATIC_STOP_ENABLE || cfg->MatchMode != HAL_OSPI_MATCH_MODE_AND)
        return HAL_ERROR;
    last_poll = *cfg;
    poll_count++;
    bus->State = HAL_OSPI_STATE_BUSY_AUTO_POLLING;
    test_octospi.SR = OCTOSPI_SR_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Abort_IT(OSPI_HandleTypeDef *bus)
{
    if (bus->State == HAL_OSPI_STATE_READY || bus->State == HAL_OSPI_STATE_ABORT)
        return HAL_ERROR;
    abort_count++;
    bus->State = HAL_OSPI_STATE_ABORT;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_MemoryMapped(OSPI_HandleTypeDef *, OSPI_MemoryMappedTypeDef *) { return HAL_ERROR; }
uint32_t HAL_OSPI_GetState(const OSPI_HandleTypeDef *bus) { return bus->State; }
uint32_t HAL_OSPI_GetError(const OSPI_HandleTypeDef *bus) { return bus->ErrorCode; }
__attribute__((weak)) void HAL_OSPI_ErrorCallback(OSPI_HandleTypeDef *) {}
__attribute__((weak)) void HAL_OSPI_AbortCpltCallback(OSPI_HandleTypeDef *) {}

static void (*after_delay)();
static int task_a, task_b;
static osThreadId_t current_task = &task_a;

osThreadId_t osThreadGetId() { return current_task; }
osStatus_t osDelay(uint32_t ticks)
{
    check(!interrupt_mask, "RTOS delay runs outside critical sections");
    test_time_us += 1000 * ticks;
    if (after_delay != nullptr)
        after_delay();
    return osOK;
}
uint32_t osKernelGetTickCount() { return (uint32_t)(test_time_us / 1000); }
uint32_t osKernelGetTickFreq() { return 1000; }

static void on_status() { BSP_W25Q64JV.OSPI_StatusMatchCallback(); }
static void on_read(uint8_t *) { BSP_W25Q64JV.OSPI_RxCallback(); }
static void on_write(uint8_t *) { BSP_W25Q64JV.OSPI_TxCallback(); }
static void service() { BSP_W25Q64JV.TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback(); }

static void terminal()
{
    handle.State = HAL_OSPI_STATE_READY;
    test_octospi.SR = 0;
}

static void finish_poll()
{
    check(handle.State == HAL_OSPI_STATE_BUSY_AUTO_POLLING, "status match belongs to an active poll");
    terminal();
    HAL_OSPI_StatusMatchCallback(&handle);
}

static void init_device()
{
    test_time_us = 1000;
    channel = {};
    dma.Instance = &channel;
    dma.State = HAL_MDMA_STATE_READY;
    handle.hmdma = &dma;
    handle.Instance = OCTOSPI2;
    handle.ErrorCode = HAL_OSPI_ERROR_NONE;
    terminal();
    abort_count = 0;
    poll_count = 0;
    wren_count = 0;
    program_count = 0;
    erase_count = 0;
    reset_count = 0;
    fail_instruction = 0;
    OSPI_Init(&handle, on_status, on_read, on_write);
    check(BSP_W25Q64JV.Init(), "valid JEDEC ID accepted");
}

static void normal_io()
{
    init_device();
    check(!BSP_W25Q64JV.Get_Buffer(W25Q64JV_FLASH_SIZE - 1, 2), "rejects read crossing end of chip");
    check(!BSP_W25Q64JV.Get_Buffer(0, 0), "rejects empty DMA request");
    check(BSP_W25Q64JV.Get_Buffer(0, OSPI_BUFFER_SIZE), "accepts full receive buffer");
    check(!BSP_W25Q64JV.Get_Buffer(8, 1), "rejects second transfer while DMA is active");
    terminal();
    HAL_OSPI_RxCpltCallback(&handle);
    service();
    check(!BSP_W25Q64JV.Is_Ready(), "read retains ownership while waiting for status");
    finish_poll();
    check(BSP_W25Q64JV.Is_Ready(), "read releases after status match");
    const uint8_t value[] = {0x12, 0x34};
    check(!BSP_W25Q64JV.Set_Buffer(value, 0, 2), "page program requires write enable");
    check(BSP_W25Q64JV.Set_Write_Enable(), "write enable accepted");
    finish_poll();
    check(!BSP_W25Q64JV.Set_Buffer(value, 255, 2), "rejects program crossing page boundary");
    check(BSP_W25Q64JV.Set_Buffer(value, 254, 2), "accepts last two bytes of page");
    check(memcmp(OSPI2_Manage_Object.Tx_Buffer, value, 2) == 0, "DMA buffer owns page payload");
    terminal();
    HAL_OSPI_TxCpltCallback(&handle);
    service();
    finish_poll();
    check(BSP_W25Q64JV.Is_Ready(), "program releases after status match");
}

static void terminal_error(bool strict)
{
    init_device();
    const uint32_t before = BSP_W25Q64JV.Get_Auto_Polling_Error_Count();
    check(BSP_W25Q64JV.Get_Buffer(0, 1), "DMA read accepted before transfer error");
    terminal();
    handle.ErrorCode = HAL_OSPI_ERROR_DMA;
    HAL_OSPI_ErrorCallback(&handle);
    service();
    const uint32_t delta = BSP_W25Q64JV.Get_Auto_Polling_Error_Count() - before;
    const bool ready = BSP_W25Q64JV.Is_Ready();
    printf("DMA error: ready=%d, new errors=%u\n", (int)ready, (unsigned)delta);
    if (strict)
        check(ready && delta == 1, "failed read is reported once at next service");
}

static void read_timeout(bool strict)
{
    init_device();
    const uint32_t before = BSP_W25Q64JV.Get_Auto_Polling_Error_Count();
    check(BSP_W25Q64JV.Get_Buffer(48, 2), "DMA read accepted before timeout");
    test_time_us += 5000000;
    service();
    check(!BSP_W25Q64JV.Is_Ready(), "transfer still owned at exact timeout");
    test_time_us++;
    service();
    const bool ready = BSP_W25Q64JV.Is_Ready();
    const bool retry = BSP_W25Q64JV.Get_Buffer(64, 1);
    printf("timeout: ready=%d, abort requests=%u, next read accepted=%d\n",
           (int)ready, (unsigned)abort_count, (int)retry);
    check(!retry, "second read cannot start while controller is still active");
    if (strict)
        check(!ready && abort_count == 1, "timeout keeps ownership and initiates one hardware abort");
    // A previously latched completion notification is delivered before recovery ends.
    HAL_OSPI_RxCpltCallback(&handle);
    service();
    check(poll_count == 0, "late DMA completion cannot submit a status read");
    if (strict && abort_count == 1)
    {
        check(!BSP_W25Q64JV.Is_Ready(), "awaits the abort terminal event");
        terminal();
        HAL_OSPI_AbortCpltCallback(&handle);
        service();
        check(BSP_W25Q64JV.Is_Ready(), "accepts ownership only after confirmed abort");
        check(BSP_W25Q64JV.Get_Auto_Polling_Error_Count() == before + 1, "counts timeout exactly once");
        check(BSP_W25Q64JV.Get_Buffer(64, 1), "a new read starts after recovery");
    }
}

static void write_poll_timeout(bool strict)
{
    init_device();
    const uint32_t before = BSP_W25Q64JV.Get_Auto_Polling_Error_Count();
    const uint8_t value = 0xb6;
    check(BSP_W25Q64JV.Set_Write_Enable(), "enables page program before fault");
    finish_poll();
    check(BSP_W25Q64JV.Set_Buffer(&value, 0, 1), "starts page programming");
    terminal();
    HAL_OSPI_TxCpltCallback(&handle);
    service();
    check(handle.State == HAL_OSPI_STATE_BUSY_AUTO_POLLING, "chip busy polling has started");
    test_time_us += 5000001;
    service();
    // Deliver a delayed upper-layer status notification during the abort window.
    HAL_OSPI_StatusMatchCallback(&handle);
    if (strict)
        check(!BSP_W25Q64JV.Is_Ready() && abort_count == 1, "stale status callback cannot end recovery");
    if (abort_count == 1)
    {
        terminal();
        HAL_OSPI_AbortCpltCallback(&handle);
        service();
        check(!BSP_W25Q64JV.Is_Ready(), "controller termination alone does not complete flash programming");
        finish_poll();
        check(BSP_W25Q64JV.Is_Ready(), "chip is reusable after WIP clears");
        check(BSP_W25Q64JV.Get_Auto_Polling_Error_Count() == before + 1, "failed programming counted once");
        check(!BSP_W25Q64JV.Set_Buffer(&value, 0, 1), "new programming requires fresh write enable");
    }
}

// Model the AND comparison that generates a status-match interrupt.
static bool match_status(uint8_t sr1)
{
    if (handle.State != HAL_OSPI_STATE_BUSY_AUTO_POLLING ||
        (sr1 & last_poll.Mask) != (last_poll.Match & last_poll.Mask))
        return false;
    finish_poll();
    return true;
}

static void reject_wren()
{
    service();
    match_status(0U);
}

static void complete_abort()
{
    check(handle.State == HAL_OSPI_STATE_ABORT, "timed out poll is aborting");
    terminal();
    HAL_OSPI_AbortCpltCallback(&handle);
    service();
    check(last_poll.Mask == 1U && match_status(0U), "recovery checks only WIP");
    check(BSP_W25Q64JV.Is_Ready(), "ready after WIP clears");
}

static void wren_rejection()
{
    init_device();
    const uint8_t value = 0x34;
    for (unsigned attempt = 0; attempt < 2; attempt++)
    {
        const uint32_t start = osKernelGetTickCount();
        after_delay = reject_wren;
        const bool result = attempt == 0 ? BSP_W25Q64JV.Write_Data(&value, 0, 1) : BSP_W25Q64JV.Erase_Sector(0);
        after_delay = nullptr;
        check(!result && osKernelGetTickCount() - start == 500U, "SR1=0 never satisfies WREN");
        check(wren_count == attempt + 1 && !program_count && !erase_count, "no write or erase without WEL");
        check(last_poll.Mask == 3U && last_poll.Match == 2U && !match_status(3U), "WIP blocks WREN even with WEL");
        test_time_us += 1000U;
        service();
        complete_abort();
        check(!BSP_W25Q64JV.Set_Sector_Erased(0), "recovery does not grant WREN");
    }
    check(!BSP_W25Q64JV.Erase_Sector(0), "caller times out before the next service tick");
    check(match_status(2U) && !BSP_W25Q64JV.Set_Sector_Erased(0), "late WEL cannot authorize a split erase");
    check(BSP_W25Q64JV.Set_Write_Enable(), "fresh WREN after rejected erase");
    finish_poll();
    current_task = &task_b;
    check(!BSP_W25Q64JV.Set_Buffer(&value, 0, 1) && !BSP_W25Q64JV.Set_Sector_Erased(0),
          "B cannot consume A's split-step WREN");
    current_task = &task_a;
    check(BSP_W25Q64JV.Set_Sector_Erased(0), "original caller retains WREN");
    finish_poll();
    check(!BSP_W25Q64JV.Set_Sector_Erased(0), "WREN is single-use");
}

static void compete_after_match()
{
    // Run B in each READY window before A returns from osDelay.
    after_delay = nullptr;
    current_task = &task_b;
    check(!BSP_W25Q64JV.Set_Write_Enable(), "B cannot replace A's WREN");
    check(!BSP_W25Q64JV.Set_Sector_Erased(0), "B cannot steal A's WREN");
    check(!BSP_W25Q64JV.Get_Buffer(0, 1), "B cannot submit a split read");
    check(!BSP_W25Q64JV.Erase_Sector(0), "B cannot claim an overlapping erase");
    current_task = &task_a;
}

static uint32_t erase_start;

static void finish_erase()
{
    service();
    if (osKernelGetTickCount() - erase_start < 650U)
    {
        check(last_poll.Mask == 1U && !match_status(1U), "erase waits for WIP");
        return;
    }
    check(match_status(0U), "erase completes beyond the default 500 ms wait");
    compete_after_match();
}

static void finish_wren()
{
    check(match_status(2U), "WEL set and WIP clear");
    compete_after_match();
    erase_start = osKernelGetTickCount();
    after_delay = finish_erase;
}

static void erase_ownership()
{
    init_device();
    check(!BSP_W25Q64JV.Erase_Sector(1), "rejects misaligned sector");
    check(!BSP_W25Q64JV.Erase_Sector(W25Q64JV_FLASH_SIZE), "rejects end of chip");
    check(!BSP_W25Q64JV.Erase_Sector(0xfffff000U), "rejects wrapped sector end");
    test_exception_number = 1;
    check(!BSP_W25Q64JV.Erase_Sector(0) && !BSP_W25Q64JV.Set_Write_Enable(), "ISR cannot claim write access");
    test_exception_number = 0;
    check(!wren_count && !erase_count, "invalid erase never issues WREN");
    const uint32_t address = W25Q64JV_FLASH_SIZE - W25Q64JV_SECTOR_SIZE;
    after_delay = finish_wren;
    check(BSP_W25Q64JV.Erase_Sector(address), "last sector erased");
    after_delay = nullptr;
    check(wren_count == 1 && erase_count == 1 && erase_address == address, "one WREN and one addressed erase");
    current_task = &task_b;
    check(BSP_W25Q64JV.Set_Write_Enable(), "B can take over after erase returns");
    finish_poll();
    current_task = &task_a;
}

static void finish_wren_only()
{
    after_delay = nullptr;
    check(match_status(2U), "WREN confirmed before erase");
}

static void erase_timeout()
{
    init_device();
    // Complete only WREN, then withhold the sector's status match.
    after_delay = finish_wren_only;
    const uint32_t start = osKernelGetTickCount();
    check(!BSP_W25Q64JV.Erase_Sector(0) && osKernelGetTickCount() - start == 801U,
          "sector erase wait is bounded at 800 ms after WREN");
    check(erase_count == 1 && !BSP_W25Q64JV.Is_Ready(), "timeout keeps the controller isolated");
    test_time_us += 1000U;
    service();
    complete_abort();
    current_task = &task_b;
    check(BSP_W25Q64JV.Set_Write_Enable(), "B can use device after erase timeout recovery");
    finish_poll();
    current_task = &task_a;
}

static void fault_during_erase()
{
    if (erase_count == 0)
    {
        check(match_status(2U), "WREN before asynchronous error");
        return;
    }
    after_delay = nullptr;
    terminal();
    HAL_OSPI_ErrorCallback(&handle);
    HAL_OSPI_StatusMatchCallback(&handle);
    service();
    check(match_status(0U), "fault overrides stale completion and forces a new WIP check");
}

static void controller_recovery()
{
    init_device();
    after_delay = fault_during_erase;
    check(!BSP_W25Q64JV.Erase_Sector(0) && BSP_W25Q64JV.Is_Ready(),
          "successful recovery cannot turn an asynchronous erase fault into success");
    after_delay = nullptr;
    check(BSP_W25Q64JV.Get_Buffer(0, 1), "read begins before lost abort IRQ");
    test_time_us += 5000001U;
    service();
    test_time_us += 4999999U;
    service();
    check(abort_count == 1 && !reset_count && !BSP_W25Q64JV.Is_Ready(), "drain before forced reset");
    test_time_us++;
    service();
    check(reset_count == 1 && BSP_W25Q64JV.Is_Ready(), "lost abort IRQ triggers one OSPI2 reset");

    fail_instruction = W25Q64JV_Command_SECTOR_ERASE;
    channel.CCR = MDMA_CCR_EN | MDMA_IT_CTC;
    after_delay = finish_wren_only;
    check(!BSP_W25Q64JV.Erase_Sector(0) && handle.State == HAL_OSPI_STATE_ERROR, "erase reports HAL_ERROR");
    service();
    check(reset_count == 2 && channel.CCR == 0 && dma.State == HAL_MDMA_STATE_READY && handle.Timeout == 1,
          "HAL_ERROR rebuilds OSPI2 and its MDMA channel and restores command timeout");
    check(!BSP_W25Q64JV.Is_Ready() && match_status(0U), "failed erase must confirm WIP after reset");
    check(BSP_W25Q64JV.Get_Buffer(0, 1), "read accepted after controller recovery");
    terminal();
    HAL_OSPI_RxCpltCallback(&handle);
    service();
    finish_poll();
    check(BSP_W25Q64JV.Is_Ready(), "callbacks still routed after reset");

    channel.CISR = MDMA_FLAG_CRQA;
    fail_instruction = W25Q64JV_Command_FAST_READ_QUAD_IO;
    check(!BSP_W25Q64JV.Get_Buffer(0, 1), "read submission failure reported");
    service();
    check(reset_count == 2 && !BSP_W25Q64JV.Is_Initialized() && !BSP_W25Q64JV.Is_Ready(),
          "outstanding MDMA request prevents reset and buffer reuse");
}

static bool second_accepted;
static uint8_t second_value;

static void finish_read()
{
    check(handle.State == HAL_OSPI_STATE_BUSY_RX, "a read DMA is active at the scheduling point");
    OSPI2_Manage_Object.Rx_Buffer[0] = (uint8_t)last_command.Address;
    terminal();
    HAL_OSPI_RxCpltCallback(&handle);
    service();
    finish_poll();
}

static void schedule_reader_b()
{
    // A is asleep in Wait_Ready. Its status interrupt fires, then B runs
    // before A can resume and copy the completed chunk.
    finish_read();
    current_task = &task_b;
    after_delay = finish_read;
    second_accepted = BSP_W25Q64JV.Read_Data(&second_value, 0x72, 1);
    current_task = &task_a;
    after_delay = nullptr;
}

static void read_ownership(bool strict)
{
    init_device();
    uint8_t first_value = 0;
    second_value = 0;
    after_delay = schedule_reader_b;
    const bool first_accepted = BSP_W25Q64JV.Read_Data(&first_value, 0x31, 1);
    after_delay = nullptr;
    printf("read ownership: A ok=%d, A byte=0x%02x, B ok=%d, B byte=0x%02x\n",
           (int)first_accepted, (unsigned)first_value, (int)second_accepted, (unsigned)second_value);
    check(first_accepted, "A completes the accepted read");
    if (second_accepted)
        check(second_value == 0x72, "B receives its requested byte when admitted");
    if (strict)
        check(first_value == 0x31, "A receives the byte from its own address");
    current_task = &task_b;
    after_delay = finish_read;
    check(BSP_W25Q64JV.Read_Data(&second_value, 0x72, 1) && second_value == 0x72,
          "B can read after A returns");
    after_delay = nullptr;
    current_task = &task_a;
}

int main(int argc, char **argv)
{
    const bool strict = argc == 2 && strcmp(argv[1], "--strict") == 0;
    const bool recovery = strict || (argc == 2 && strcmp(argv[1], "--strict-recovery") == 0);
    const bool ownership = strict || (argc == 2 && strcmp(argv[1], "--strict-ownership") == 0);
    if (argc != 1 && !(recovery || ownership))
        return 2;
    normal_io();
    wren_rejection();
    if (!ownership || recovery)
    {
        terminal_error(recovery);
        read_timeout(recovery);
        write_poll_timeout(recovery);
        erase_timeout();
        controller_recovery();
    }
    if (!recovery || ownership)
    {
        read_ownership(ownership);
        erase_ownership();
    }
    return failures == 0 ? 0 : 1;
}
