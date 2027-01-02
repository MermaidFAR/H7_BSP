/**
 * @file    sys_blackbox.h
 * @author  zzm
 * @brief   多任务通道采集，控制任务统一采样，存储任务编码 BB02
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

#include "sys_recording.h"
#include <stddef.h>
#include <type_traits>

class Class_Sys_Blackbox
{
  public:
    /** @brief 启动请求前选择模式。自动模式要求主电源连续稳定至少 250 ms。 */
    bool Set_Mode(Enum_Blackbox_Mode mode) { return Sys_Blackbox_Set_Mode(mode); }

    /** @brief 请求开始记录。重复请求不会切区，用 Sys_Recording_Status().Active 确认已开始。 */
    bool Start_Run() { return Sys_Blackbox_Start_Run(); }

    /** @brief 申请快照，原因最多 32 字节。未采集、快照繁忙或冷却中会返回 false。 */
    bool Trigger(const char *reason) { return Sys_Blackbox_Trigger(reason); }

    /** @brief 前后窗口各 0～10000 ms，合计 1～12000 ms。 */
    bool Set_Snapshot_Window(uint32_t before_ms, uint32_t after_ms)
    {
        return Sys_Blackbox_Set_Window(before_ms, after_ms);
    }

    /** @brief 运行前设置频率，须整除 1000 Hz 且为每个固定通道频率的整数倍。 */
    bool Set_Sample_Rate(uint32_t hz);

    /** @brief CH2～15 临时 float 值在下一有效采样拍消费。多次发布取最新值。 */
    bool Set_Value(uint32_t channel, float value) { return Sys_Blackbox_Set_Value(channel, value); }

    /** @brief CH2～15 绑定自然对齐的长期变量，hz=0 继承全局采样率。
     *  @note 支持 bool、8/16/32 位定宽整数和 float。名称最多 15 B，单位最多 7 B。
     *        每路仅保证单个标量读取，多路同拍一致性由调用者在发布时保证。
     */
    template <typename T>
    bool Register(uint32_t channel, const volatile T *source, uint32_t hz = 0, const char *name = "",
                  const char *unit = "", float scale = 1.0f)
    {
        constexpr uint8_t type = std::is_same<T, bool>::value       ? 1
                                 : std::is_same<T, int8_t>::value   ? 2
                                 : std::is_same<T, uint8_t>::value  ? 3
                                 : std::is_same<T, int16_t>::value  ? 4
                                 : std::is_same<T, uint16_t>::value ? 5
                                 : std::is_same<T, int32_t>::value  ? 6
                                 : std::is_same<T, uint32_t>::value ? 7
                                 : std::is_same<T, float>::value    ? 8
                                                                    : 0;
        static_assert(type != 0, "BB02 requires bool, fixed-width 8/16/32-bit integer or float");
        return Bind(channel, source, type, hz, name, unit, scale);
    }
    bool Register(uint32_t, decltype(nullptr)) { return false; }

    /** @brief 释放变量前先解绑。本轮已登记的类型、频率和比例保持不变。 */
    bool Unregister(uint32_t channel);

  private:
    bool Bind(uint32_t channel, const volatile void *source, uint8_t type, uint32_t hz, const char *name,
              const char *unit, float scale);
    friend class Class_Sys_Control;
    void Sample_1kHz(uint64_t now_us, bool safe, float voltage_v, bool sysid_active, float sysid_out);
};

extern Class_Sys_Blackbox SYS_Blackbox;

#define SYS_BLACKBOX_MAGIC 0x42423031U
#define SYS_BLACKBOX_CAPACITY 512U
#define SYS_BLACKBOX_CHANNEL_COUNT 11U // BB01 兼容输入
#define SYS_BLACKBOX_MAX_CHANNELS 16U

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
    bool Protected;
    bool Hold_Error;
};

/** @brief 兼容 BB01 的单生产者 float 输入，内部转换为 BB02 样本。业务层使用 Set_Value 或 Register。 */
bool Sys_Blackbox_Push(const Struct_Sys_Blackbox_Frame *frame);
void Sys_Blackbox_Set_Enabled(bool enabled);
bool Sys_Blackbox_Is_Enabled(void);
void Sys_Blackbox_Set_Frozen(bool frozen);
bool Sys_Blackbox_Is_Frozen(void);
/** @brief 待机时保留历史运行或存储异常时返回 true，独立于手动冻结。 */
bool Sys_Blackbox_Is_Protected(void);
bool Sys_Blackbox_Is_Held(void);
/** @brief 只清当前活动波形区。正在写快照时拒绝。 */
bool Sys_Blackbox_Clear(void);
void Sys_Blackbox_Get_Stats(Struct_Sys_Blackbox_Stats *out);

#endif /* __cplusplus */
#endif /* SYS_BLACKBOX_H */
