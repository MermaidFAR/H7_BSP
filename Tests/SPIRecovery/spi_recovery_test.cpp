#include "bsp_spi.h"
#include "sys_critical.h"
#include "bsp_bmi088.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

SPI_TypeDef test_spi{};
DMA_TypeDef test_dma_controller{};
DMA_Stream_TypeDef test_tx_stream{}, test_rx_stream{};
unsigned interrupt_mask;
static SPI_HandleTypeDef bus{};
static DMA_HandleTypeDef tx_dma{}, rx_dma{};
static unsigned samples, starts, aborts;
static bool deny_spi_abort, stuck_rx, callback_during_abort, reject_dma_init;
static const uint8_t reg = 0x80;

static void expect(bool condition, const char *message)
{
    if (!condition) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
}

static uint8_t begin_read()
{
    return SPI_Transmit_Receive_Data(&bus, nullptr, 0, GPIO_PIN_RESET, &reg, 1, 3);
}

void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState) {}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *, const uint8_t *, uint16_t, uint32_t) { return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, const uint8_t *, uint8_t *, uint16_t, uint32_t) { return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *, const uint8_t *, uint16_t) { return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *spi, const uint8_t *, uint8_t *, uint16_t)
{
    ++starts;
    spi->Instance->CFG1 = SPI_CFG1_TXDMAEN | SPI_CFG1_RXDMAEN;
    spi->Instance->CR1 = SPI_CR1_SPE | SPI_CR1_CSTART;
    spi->State = HAL_SPI_STATE_BUSY_TX_RX;
    tx_dma.State = rx_dma.State = HAL_DMA_STATE_BUSY;
    test_rx_stream.CR = test_tx_stream.CR = DMA_SxCR_EN;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef *dma)
{
    expect(!interrupt_mask, "blocking DMA abort called with interrupts masked");
    if (dma->State != HAL_DMA_STATE_BUSY) {
        dma->ErrorCode = HAL_DMA_ERROR_NO_XFER;
        return HAL_ERROR;
    }
    if (dma == &rx_dma && stuck_rx) {
        dma->State = HAL_DMA_STATE_ERROR;
        dma->ErrorCode = HAL_DMA_ERROR_TIMEOUT;
        return HAL_ERROR;
    }
    static_cast<DMA_Stream_TypeDef *>(dma->Instance)->CR &= ~DMA_SxCR_EN;
    dma->State = HAL_DMA_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *dma)
{
    expect(!interrupt_mask, "blocking DMA init called with interrupts masked");
    expect((static_cast<DMA_Stream_TypeDef *>(dma->Instance)->CR & DMA_SxCR_EN) == 0,
           "DMA init called before stream stopped");
    if (reject_dma_init) {
        // Vendor HAL_DMA_Init reports an invalid FIFO config with its handle already READY.
        dma->ErrorCode = HAL_DMA_ERROR_PARAM;
        dma->State = HAL_DMA_STATE_READY;
        dma->Lock = HAL_UNLOCKED;
        return HAL_ERROR;
    }
    dma->ErrorCode = HAL_DMA_ERROR_NONE;
    dma->State = HAL_DMA_STATE_READY;
    dma->Lock = HAL_UNLOCKED;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *spi)
{
    expect(!interrupt_mask, "blocking SPI abort called with interrupts masked");
    ++aborts;
    if (callback_during_abort) {
        expect(!SPI_Recover(spi), "second caller acquired recovery in progress");
        HAL_SPI_TxRxCpltCallback(spi);
        expect(begin_read() == HAL_BUSY, "late completion released the bus during abort");
    }
    if (deny_spi_abort) {
        spi->ErrorCode = HAL_SPI_ERROR_ABORT;
        spi->State = HAL_SPI_STATE_READY;
        return HAL_ERROR;
    }
    bool timed_out = false;
    if (spi->Instance->CFG1 & SPI_CFG1_TXDMAEN) HAL_DMA_Abort(spi->hdmatx);
    if (spi->Instance->CFG1 & SPI_CFG1_RXDMAEN) {
        timed_out = HAL_DMA_Abort(spi->hdmarx) != HAL_OK && spi->hdmarx->ErrorCode == HAL_DMA_ERROR_TIMEOUT;
    }
    spi->Instance->CFG1 &= ~(SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN);
    spi->Instance->CR1 &= ~(SPI_CR1_SPE | SPI_CR1_CSTART);
    spi->State = HAL_SPI_STATE_READY;
    // As in the bundled HAL, an existing abort bit also affects the return value.
    if (timed_out || (spi->ErrorCode & HAL_SPI_ERROR_ABORT)) {
        spi->ErrorCode = HAL_SPI_ERROR_ABORT;
        return HAL_ERROR;
    }
    spi->ErrorCode = HAL_SPI_ERROR_NONE;
    return HAL_OK;
}

// Exercise the production BMI088 scheduler, with one queued accelerometer read.
class TestImu : public Class_BMI088
{
  public:
    void prepare()
    {
        SPI_Manage_Object = &SPI2_Manage_Object;
        Init_Finished_Flag = true;
        Mark_Ready(BMI088_SENSOR_ACCEL, 9000);
    }
};
uint8_t Class_BMI088_Accel::SPI_Request_Accel() { return begin_read(); }
uint8_t Class_BMI088_Accel::SPI_Request_Temperature() { std::abort(); }
uint8_t Class_BMI088_Gyro::SPI_Request_Gyro() { std::abort(); }

static void test_imu_retry()
{
    TestImu imu;
    imu.prepare();
    imu.BMI088_Service_Transfer();
    expect(starts == 1, "accelerometer request did not start");
    test_now_us += 1000;
    stuck_rx = true;
    imu.BMI088_Service_Transfer(true);
    const unsigned attempts = aborts;
    expect(attempts != 0, "task did not attempt abort");
    imu.BMI088_Service_Transfer();
    expect(starts == 1 && aborts == attempts, "IRQ initiated a retry while recovery was pending");
    stuck_rx = false;
    test_rx_stream.CR &= ~DMA_SxCR_EN;
    test_now_us += 9999;
    imu.BMI088_Service_Transfer(true);
    expect(aborts == attempts, "task retried sooner than the configured interval");
    ++test_now_us;
    imu.BMI088_Service_Transfer(true);
    imu.BMI088_Service_Transfer();
    expect(starts == 2, "interrupted request did not resume once after recovery");
    imu.BMI088_Service_Transfer();
    expect(starts == 2, "duplicate submission after recovery");
    expect(imu.Get_SPI_Recovery_Last_Reason() == BMI088_SPI_RECOVERY_ACCEL_TIMEOUT,
           "retry lost the reason the accelerometer transfer was aborted");
    expect(imu.Get_SPI_Accel_Timeout_Counter() == 1, "one timeout was counted multiple times");
}

int main(int argc, char **argv)
{
    expect(argc == 2, "expected test case name");
    bus.Instance = SPI2;
    tx_dma.Instance = DMA1_Stream1;
    rx_dma.Instance = DMA1_Stream0;
    tx_dma.State = rx_dma.State = HAL_DMA_STATE_READY;
    bus.hdmatx = &tx_dma;
    bus.hdmarx = &rx_dma;
    bus.State = HAL_SPI_STATE_READY;
    SPI_Init(&bus, [](uint8_t *, uint8_t *, uint16_t, uint16_t) { ++samples; });
    if (!std::strcmp(argv[1], "imu_retry")) { test_imu_retry(); return 0; }
    const bool idle = !std::strcmp(argv[1], "idle");
    stuck_rx = !std::strcmp(argv[1], "dma_timeout");
    deny_spi_abort = !std::strcmp(argv[1], "spi_abort_error");
    callback_during_abort = !std::strcmp(argv[1], "late_completion");
    if (!std::strcmp(argv[1], "dma_reinit_error")) {
        reject_dma_init = true;
        rx_dma.State = HAL_DMA_STATE_ERROR;
        expect(!SPI_Recover(&bus), "initial DMA re-init failure was ignored");
        expect(!SPI_Recover(&bus), "HAL READY with a DMA init error passed on retry");
        expect(begin_read() == HAL_BUSY, "new transaction accepted after repeated DMA init failure");
        reject_dma_init = false;
        expect(SPI_Recover(&bus), "valid DMA configuration failed to recover");
        expect(begin_read() == HAL_OK, "new read rejected after DMA re-init");
        return 0;
    }
    if (!idle) expect(begin_read() == HAL_OK, "start original transfer");
    expect(SPI_Recover(&bus) == !(stuck_rx || deny_spi_abort), "incorrect recovery return value");
    if (stuck_rx || deny_spi_abort) {
        expect(begin_read() == HAL_BUSY, "new transaction accepted after failed recovery");
        HAL_SPI_ErrorCallback(&bus);
        HAL_SPI_TxRxCpltCallback(&bus);
        expect(begin_read() == HAL_BUSY, "late callback released the failed transaction");
        if (stuck_rx) {
            expect(!SPI_Recover(&bus), "DMA still enabled but recovery reported success");
            expect(begin_read() == HAL_BUSY, "still-enabled stream accepted a new transfer");
        }
        // The hardware has since honoured the disable request. Retry on the next service tick.
        stuck_rx = deny_spi_abort = false;
        test_rx_stream.CR &= ~DMA_SxCR_EN;
        expect(SPI_Recover(&bus), "later task retry did not report success");
    }
    expect(samples == 0, "aborted sensor samples were published");
    expect(begin_read() == HAL_OK, "bus did not resume after hardware became idle");
    HAL_SPI_TxRxCpltCallback(&bus);
    expect(samples == 1, "first fresh sample did not reach the callback exactly once");
    return 0;
}
