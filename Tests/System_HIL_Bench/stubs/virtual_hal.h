#ifndef HIL_VIRTUAL_HAL_H
#define HIL_VIRTUAL_HAL_H

#include <array>
#include <cstdint>

namespace hil_hal
{
struct Frame
{
    uint32_t id = 0;
    uint8_t len = 0;
    std::array<uint8_t, 8> data{};
};

struct BusStats
{
    uint64_t tx = 0;         // 帧离开发送邮箱、到达虚拟总线后才计入。
    uint64_t rx = 0;         // 生产中断回调从接收 FIFO 读取一帧后计入。
    uint64_t blocked = 0;    // 记录发送方查询到邮箱已满的次数。
    uint64_t rx_dropped = 0;
    uint64_t cancelled = 0;
};

uint64_t now_us();
void advance_us(uint64_t delta);
void set_voltage(float volts);
void set_adc_valid(bool valid);
void set_imu_connected(bool connected);

// 总线编号与板卡丝印一致，取值为 1、2、3。
void set_tx_blocked(unsigned bus, bool blocked);
void set_tx_observer(void (*observer)(unsigned bus, const Frame &frame));
bool pop_tx(unsigned bus, Frame &frame);
bool inject_rx(unsigned bus, const Frame &frame);
BusStats stats(unsigned bus);
}
#endif
