#include "virtual_hal.h"
#include "bsp_bmi088.h"
#include "bsp_power.h"
#include "cmsis_os2.h"
#include "fdcan.h"
#include "sys_init.h"
#include "sys_timestamp.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

struct Hil_Message_Queue
{
    std::vector<uint8_t> storage;
    size_t capacity = 0;
    size_t width = 0;
    size_t head = 0;
    size_t count = 0;
};

namespace
{
using hil_hal::Frame;

// 三条总线均使用板级配置中的八个发送邮箱和十六个 FIFO0 接收元素。
constexpr unsigned tx_depth = 8;
constexpr unsigned rx_depth = 16;
struct Mailbox
{
    Frame frame;
    uint32_t bit;
};

struct Controller
{
    FDCAN_GlobalTypeDef registers{};
    std::deque<Mailbox> tx;
    std::deque<Frame> rx;
    hil_hal::BusStats counts;
    uint32_t last_request = 0;
    unsigned next_slot = 0;
    bool started = false;
    bool rx_interrupt = false;
    bool blocked = false;
};

std::array<Controller, 3> buses;
std::array<Hil_Message_Queue, 3> queues;
uint32_t interrupt_mask = 0;
uint32_t thread_flags = 0;
bool in_rx_isr = false;
uint64_t clock_us = 0;
uint64_t imu_sample_us = 0;
bool imu_connected = true;
float rail_voltage = 24.0f;
bool adc_valid = true;
void (*tx_observer)(unsigned, const Frame &) = nullptr;

Controller &controller(const FDCAN_HandleTypeDef *handle)
{
    for (auto &bus : buses)
    {
        if (handle && handle->Instance == &bus.registers)
            return bus;
    }
    std::abort();
}

void apply_cancellations(Controller &bus)
{
    const uint32_t cancelled = bus.registers.TXBCR;
    if (cancelled)
    {
        for (auto it = bus.tx.begin(); it != bus.tx.end();)
        {
            if (cancelled & it->bit)
            {
                it = bus.tx.erase(it);
                ++bus.counts.cancelled;
            }
            else
                ++it;
        }
        bus.registers.TXBRP &= ~cancelled;
        bus.registers.TXBCR = 0;
    }
}

void dispatch_rx()
{
    if (interrupt_mask || in_rx_isr)
        return;
    in_rx_isr = true;
    FDCAN_HandleTypeDef *handles[] = {&hfdcan1, &hfdcan2, &hfdcan3};
    for (size_t i = 0; i < buses.size(); ++i)
    {
        if (buses[i].rx_interrupt && !buses[i].rx.empty())
            HAL_FDCAN_RxFifo0Callback(handles[i], FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    }
    in_rx_isr = false;
}
}

extern "C"
{
FDCAN_HandleTypeDef hfdcan1{&buses[0].registers};
FDCAN_HandleTypeDef hfdcan2{&buses[1].registers};
FDCAN_HandleTypeDef hfdcan3{&buses[2].registers};
osThreadId_t CanTxTaskHandle = &thread_flags;
}

namespace hil_hal
{
uint64_t now_us() { return clock_us; }

void advance_us(uint64_t delta)
{
    clock_us += delta;
    if (imu_connected)
        imu_sample_us = clock_us;
}

void set_voltage(float volts) { rail_voltage = volts; }
void set_adc_valid(bool valid) { adc_valid = valid; }
void set_imu_connected(bool connected) { imu_connected = connected; }

void set_tx_blocked(unsigned number, bool blocked)
{
    buses.at(number - 1).blocked = blocked;
}

void set_tx_observer(void (*observer)(unsigned, const Frame &))
{
    tx_observer = observer;
}

bool pop_tx(unsigned number, Frame &frame)
{
    auto &bus = buses.at(number - 1);
    apply_cancellations(bus);
    if (bus.blocked || bus.tx.empty())
        return false;
    const Mailbox &entry = bus.tx.front();
    bus.registers.TXBRP &= ~entry.bit;
    frame = entry.frame;
    bus.tx.pop_front();
    ++bus.counts.tx;
    if (tx_observer)
        tx_observer(number, frame);
    return true;
}

bool inject_rx(unsigned number, const Frame &frame)
{
    auto &bus = buses.at(number - 1);
    if (!bus.started || frame.id > 0x7ff || frame.len > frame.data.size() || bus.rx.size() == rx_depth)
    {
        ++bus.counts.rx_dropped;
        return false;
    }
    bus.rx.push_back(frame);
    dispatch_rx();
    return true;
}

BusStats stats(unsigned number) { return buses.at(number - 1).counts; }
}

uint64_t SYS_Timestamp_Get_Microsecond(void) { return clock_us; }
unsigned int System_Get_Init_Errors(void) { return SYSTEM_INIT_ERROR_NONE; }
uint32_t Hil_Get_Interrupt_Mask(void) { return interrupt_mask; }

void Hil_Set_Interrupt_Mask(uint32_t mask)
{
    interrupt_mask = mask;
    if (!mask)
    {
        for (auto &bus : buses)
            apply_cancellations(bus);
        dispatch_rx();
    }
}

bool Hil_Power::Get_Power_Voltage(float *voltage, uint64_t *timestamp) const
{
    if (!voltage)
        return false;
    *voltage = adc_valid ? rail_voltage : 0.0f;
    if (timestamp)
        *timestamp = adc_valid ? clock_us : 0;
    return adc_valid;
}

bool Hil_IMU::Get_Health_Snapshot(Struct_BMI088_Health_Snapshot &snapshot, uint64_t &sample_us) const
{
    snapshot = {};
    // 断线后保留最后一份有效样本，生产健康服务据其龄期判断失联。
    snapshot.Published_At_Us = imu_sample_us;
    sample_us = imu_sample_us;
    return sample_us != 0;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, const FDCAN_FilterTypeDef *filter)
{
    return filter && filter->IdType == FDCAN_STANDARD_ID && filter->FilterType == FDCAN_FILTER_MASK &&
           filter->FilterConfig == FDCAN_FILTER_TO_RXFIFO0 && filter->FilterID1 == 0 && filter->FilterID2 == 0
           ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t standard,
                                               uint32_t extended, uint32_t remote_standard,
                                               uint32_t remote_extended)
{
    return standard == FDCAN_REJECT && extended == FDCAN_REJECT &&
           remote_standard == FDCAN_REJECT_REMOTE && remote_extended == FDCAN_REJECT_REMOTE
           ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle, uint32_t flags, uint32_t)
{
    controller(handle).rx_interrupt = (flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle)
{
    controller(handle).started = true;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *handle)
{
    auto &bus = controller(handle);
    if (!bus.started || bus.blocked || bus.tx.size() == tx_depth)
    {
        ++bus.counts.blocked;
        return 0;
    }
    return static_cast<uint32_t>(tx_depth - bus.tx.size());
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *handle,
                                                const FDCAN_TxHeaderTypeDef *header, const uint8_t *data)
{
    auto &bus = controller(handle);
    if (!header || !data || header->Identifier > 0x7ff || header->DataLength > 8 ||
        header->IdType != FDCAN_STANDARD_ID || header->TxFrameType != FDCAN_DATA_FRAME ||
        header->FDFormat != FDCAN_CLASSIC_CAN || !bus.started || bus.blocked || bus.tx.size() == tx_depth)
        return HAL_ERROR;

    while (bus.registers.TXBRP & (1U << bus.next_slot))
        bus.next_slot = (bus.next_slot + 1) % tx_depth;
    const uint32_t bit = 1U << bus.next_slot;
    bus.next_slot = (bus.next_slot + 1) % tx_depth;
    Frame frame{header->Identifier, static_cast<uint8_t>(header->DataLength), {}};
    std::copy_n(data, frame.len, frame.data.begin());
    bus.tx.push_back({frame, bit});
    bus.registers.TXBRP |= bit;
    bus.last_request = bit;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *handle)
{
    return controller(handle).last_request;
}

uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *handle, uint32_t fifo)
{
    return fifo == FDCAN_RX_FIFO0 ? static_cast<uint32_t>(controller(handle).rx.size()) : 0;
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo,
                                         FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
    auto &bus = controller(handle);
    if (fifo != FDCAN_RX_FIFO0 || !header || !data || bus.rx.empty())
        return HAL_ERROR;
    const Frame &frame = bus.rx.front();
    *header = {frame.id, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, frame.len, FDCAN_CLASSIC_CAN};
    std::copy_n(frame.data.begin(), frame.len, data);
    bus.rx.pop_front();
    ++bus.counts.rx;
    return HAL_OK;
}

void Error_Handler(void) { std::abort(); }

osMessageQueueId_t osMessageQueueNew(uint32_t count, uint32_t size, const osMessageQueueAttr_t *attr)
{
    if (count == 0 || size == 0 || attr)
        return nullptr;
    for (auto &queue : queues)
    {
        if (queue.capacity == 0)
        {
            queue.capacity = count;
            queue.width = size;
            queue.storage.resize(static_cast<size_t>(count) * size);
            return &queue;
        }
    }
    return nullptr;
}

osStatus_t osMessageQueuePut(osMessageQueueId_t queue, const void *message, uint8_t priority, uint32_t timeout)
{
    if (!queue || !message || timeout || priority || interrupt_mask)
        return osErrorParameter;
    if (queue->count == queue->capacity)
        return osErrorResource;
    const size_t slot = (queue->head + queue->count) % queue->capacity;
    std::memcpy(queue->storage.data() + slot * queue->width, message, queue->width);
    ++queue->count;
    return osOK;
}

osStatus_t osMessageQueueGet(osMessageQueueId_t queue, void *message, uint8_t *priority, uint32_t timeout)
{
    if (!queue || !message || timeout || interrupt_mask)
        return osErrorParameter;
    if (queue->count == 0)
        return osErrorResource;
    std::memcpy(message, queue->storage.data() + queue->head * queue->width, queue->width);
    queue->head = (queue->head + 1) % queue->capacity;
    --queue->count;
    if (priority)
        *priority = 0;
    return osOK;
}

uint32_t osThreadFlagsSet(osThreadId_t thread, uint32_t flags)
{
    if (thread != CanTxTaskHandle || interrupt_mask)
        std::abort();
    thread_flags |= flags;
    return thread_flags;
}
