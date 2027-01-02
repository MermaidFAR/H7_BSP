/**
 * @file    sys_blackbox.h
 * @author  zzm
 * @brief   多任务通道采集，控制任务统一提交 BB01 帧
 */

#ifndef SYS_BLACKBOX_H
#define SYS_BLACKBOX_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief C 设备驱动发布通道值，与 SYS_Blackbox.Set_Value 共用通道缓存。 */
bool Sys_Blackbox_Set_Value(uint32_t channel, float value);

#ifdef __cplusplus
}

class Class_Sys_Blackbox
{
  public:
    /** @brief 发布通道 2～10 的值，下次采样取最后一次写入，未续写则该通道无效。 */
    bool Set_Value(uint32_t channel, float value) { return Sys_Blackbox_Set_Value(channel, value); }

    /** @brief 每次采样读取绑定变量。源必须持续有效且自然对齐，跨任务更新使用单次标量写。 */
    bool Register(uint32_t channel, const volatile float *source);
    bool Unregister(uint32_t channel);

  private:
    friend class Class_Sys_Control;
    void Sample_1kHz(uint64_t now_us, bool safe, float voltage_v, bool sysid_active, float sysid_out);
};

extern Class_Sys_Blackbox SYS_Blackbox;

#define SYS_BLACKBOX_MAGIC 0x42423031U
#define SYS_BLACKBOX_CAPACITY 512U
#define SYS_BLACKBOX_CHANNEL_COUNT 11U

enum Enum_Sys_Blackbox_Flag
{
    SYS_BLACKBOX_SAFE = 1U,
    SYS_BLACKBOX_SYSID_ACTIVE = 2U,
    SYS_BLACKBOX_POLICY_ACTIVE = 4U,
    SYS_BLACKBOX_CRASH_ANCHOR = 8U
};

struct Struct_Sys_Blackbox_Frame
{
    uint32_t Magic;
    uint32_t Seq;
    uint64_t Timestamp_us;
    uint16_t Flags;
    uint16_t Channel_Mask;
    float Values[SYS_BLACKBOX_CHANNEL_COUNT];
};
static_assert(sizeof(Struct_Sys_Blackbox_Frame) == 64U, "BB01 wire layout");

struct Struct_Sys_Blackbox_Stats
{
    uint32_t Pushed_Count;
    uint32_t Flushed_Count;
    uint32_t Dropped_Count;
    uint32_t Ring_High_Water;
    uint32_t TSDB_Used_Bytes;
    bool Frozen;
    bool Enabled;
};

/** @brief 仅供单一采样端入队，自动写入 Magic 和 Seq。业务层使用 Set_Value 或 Register。 */
bool Sys_Blackbox_Push(const Struct_Sys_Blackbox_Frame *frame);
void Sys_Blackbox_Set_Enabled(bool enabled);
bool Sys_Blackbox_Is_Enabled(void);
void Sys_Blackbox_Set_Frozen(bool frozen);
bool Sys_Blackbox_Is_Frozen(void);
bool Sys_Blackbox_Clear(void);
void Sys_Blackbox_Get_Stats(Struct_Sys_Blackbox_Stats *out);

#endif /* __cplusplus */
#endif /* SYS_BLACKBOX_H */
