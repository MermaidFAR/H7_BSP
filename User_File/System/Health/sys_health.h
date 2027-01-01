/**
 * @file    sys_health.h
 * @author  zzm
 * @brief   健康状态与调试快照接口
 */

#ifndef SYS_HEALTH_H
#define SYS_HEALTH_H

#include "sys_profile.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define SYS_HEALTH_PERIOD_MS 50
#define SYS_HEALTH_STALE_TIMEOUT_US (6ULL * SYS_HEALTH_PERIOD_MS * 1000ULL)
#define SYS_HEALTH_IMU_TIMEOUT_MS 100
#define SYS_HEALTH_STARTUP_TIMEOUT_MS 1000
#define SYS_HEALTH_RECOVERY_CHECKS 2
#define SYS_HEALTH_ABI_VERSION 6

#ifndef SYS_HEALTH_MAX_DEVICES
#define SYS_HEALTH_MAX_DEVICES 48
#endif

// 24 V 供电系统的默认欠压阈值，按整车供电配置覆盖。
#ifndef SYS_HEALTH_MIN_POWER_V
#define SYS_HEALTH_MIN_POWER_V 18.0f
#endif

typedef enum Enum_Sys_Health_State
{
    HEALTH_DISABLED = 0,
    HEALTH_STARTING,
    HEALTH_OK,
    HEALTH_WARN,
    HEALTH_OFFLINE,
    HEALTH_FAULT,
    HEALTH_UNINIT,
} Enum_Sys_Health_State;

typedef enum Enum_Sys_Health_Device_Type
{
    HEALTH_DEVICE_GENERIC = 0,
    HEALTH_DEVICE_MOTOR,
    HEALTH_DEVICE_REMOTE,
    HEALTH_DEVICE_SENSOR,
    HEALTH_DEVICE_COMM,
    HEALTH_DEVICE_POWER,
} Enum_Sys_Health_Device_Type;

typedef enum Enum_Sys_Health_Reason
{
    HEALTH_REASON_NONE = 0,
    HEALTH_REASON_NO_DATA = 1 << 0,
    HEALTH_REASON_STALE = 1 << 1,
    HEALTH_REASON_SPI = 1 << 2,
    HEALTH_REASON_RECOVERY = 1 << 3,
    HEALTH_REASON_SAMPLE_LOSS = 1 << 4,
    HEALTH_REASON_INVALID_SAMPLE = 1 << 5,
    HEALTH_REASON_TIMESTAMP = 1 << 6,
    HEALTH_REASON_FILTER_RESET = 1 << 7,
    HEALTH_REASON_RECOVERING = 1 << 8,
    HEALTH_REASON_ADC = 1 << 9,
    HEALTH_REASON_UNDERVOLTAGE = 1 << 10,
    HEALTH_REASON_DEVICE_FAULT = 1 << 11,
    HEALTH_REASON_INIT_FAILED = 1 << 12,
} Enum_Sys_Health_Reason;

typedef struct Struct_Sys_Health_Item
{
    Enum_Sys_Health_State State;
    uint32_t Reason;
    uint32_t Data_Age_ms; ///< 龄期未知或超过范围时取 UINT32_MAX。
} Struct_Sys_Health_Item;

/**
 * @brief 单个已注册设备的健康采样快照，由设备探针回调填充。
 * @note Name 应指向生命周期覆盖运行期的静态字符串（如 "DJI"、"DM"、"QD4310"、"RC"、"Vision"）。
 * @note 零初始化后 Optional 为 false（安全关键设备），离线或故障将阻断 Safe_To_Run；
 *       仅对不影响安全运行的辅助设备（如视觉上位机、非关键传感器）显式置 Optional = true。
 */
typedef struct Struct_Sys_Health_Device_Sample
{
    const char *Name;                 ///< 静态设备名
    Enum_Sys_Health_Device_Type Type; ///< 设备类别
    const void *Bus;                  ///< 可选总线句柄（FDCAN/UART/SPI/USB 等，无则 NULL）
    uint32_t Id;                      ///< 可选设备标识（CAN 反馈 ID / 节点号 / 通道号，无则 0）
    uint64_t Last_Feedback_us;        ///< 最新有效数据时间戳 (us)
    uint64_t Feedback_Timeout_us;     ///< 离线超时阈值 (us)
    bool Feedback_Received;           ///< 是否已收到过首帧有效数据
    bool Enabled;                     ///< 是否处于使能/激活态
    bool Device_Fault;                ///< 设备自报故障（驱动报错、CRC/硬件异常等）
    bool Optional;                    ///< false: 安全关键；true: 辅助设备，异常仅告警不阻断运动许可
} Struct_Sys_Health_Device_Sample;

/**
 * @brief 通用设备健康探针回调。
 * @param context 注册时传入的实例上下文。
 * @param sample 输出采样结构体（进入回调前已清零）。
 * @return true 采样有效并计入整车健康；false 实例尚未就绪，跳过本周期。
 * @note 回调在 StatusTask 上下文执行，内部不应阻塞或修改设备控制指令。
 */
typedef bool (*Sys_Health_Device_Probe_t)(void *context, Struct_Sys_Health_Device_Sample *sample);

typedef struct Struct_Sys_Health_Device
{
    Struct_Sys_Health_Item Health;
    const char *Name;
    const void *Bus;
    uint32_t Id;
    Enum_Sys_Health_Device_Type Type;
    bool Enabled;
    bool Optional;
} Struct_Sys_Health_Device;

/**
 * @brief 整车健康快照。
 * @note 异步读取时核对 ABI 与首尾序号，并在读完后复查 Sequence，接受序号一致的偶数版本。
 */
typedef struct Struct_Sys_Health
{
    uint32_t Sequence;
    uint16_t ABI_Version;
    uint16_t ABI_Size;
    uint64_t Updated_At_us;
    uint32_t Update_Count;
    uint32_t Init_Errors;
    Enum_Sys_Health_State Overall_State;
    uint8_t Safe_To_Run;
    // 启动等待首帧的设备只计入 Device_Count。
    uint8_t Online_Device_Count;
    uint8_t Offline_Device_Count;
    uint32_t Device_Count;
    float Power_Voltage_V;
    Struct_Sys_Health_Item IMU;
    Struct_Sys_Health_Item Power;
    Struct_Sys_Health_Device Device[SYS_HEALTH_MAX_DEVICES];
    Struct_Sys_Health_Item Flash;
    Struct_Sys_Profile_Stat Profile[SYS_PROFILE_MAX_SLOTS];
    uint8_t Crash_Record_Pending;
    uint8_t Crash_Boot_Count;
    uint32_t Sequence_End;
} Struct_Sys_Health;

extern volatile Struct_Sys_Health SYS_Health;
extern volatile uint8_t SYS_Health_Buzzer_Mute;

/** @brief 启动时初始化；Init/Update 仅限健康任务调用，不影响已注册的设备探针。 */
void Sys_Health_Init(void);
void Sys_Health_Update(void);
/** @brief 注册通用设备健康探针（电机、遥控、视觉、传感器等共用）；参数无效、槽满或重复注册返回 false。 */
bool Sys_Health_Register_Device(Sys_Health_Device_Probe_t probe, void *context);
/** @brief 注销通用设备健康探针；未找到匹配项返回 false。 */
bool Sys_Health_Unregister_Device(Sys_Health_Device_Probe_t probe, void *context);
/** @brief 任务上下文获取一致副本；包含短暂关中断复制。 */
bool Sys_Health_GetSnapshot(Struct_Sys_Health *snapshot);
/** @brief 读取运动许可，快照超时或更新时间异常时返回 false。 */
bool Sys_Health_Is_Safe(void);
Enum_Sys_Health_State Sys_Health_Get_Overall_State(void);
void Sys_Health_Set_Buzzer_Mute(bool mute);

#ifdef __cplusplus
}
#endif

#endif
