/**
 * @file bsp_bmi088.h
 * @author zzm
 * @brief BMI088设备驱动与VQF姿态解算
 */

#ifndef BSP_BMI088_H
#define BSP_BMI088_H

/* Includes ------------------------------------------------------------------*/

#include "Accel/bsp_bmi088_accel.h"
#include "Gyro/bsp_bmi088_gyro.h"
#include "alg_filter_vqf.h"
#include "alg_quaternion.h"
#include "sys_critical.h"

extern "C"
{
#include "cmsis_os2.h"
}

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

enum Enum_BMI088_Accel_Reject_Reason : uint8_t
{
    BMI088_ACCEL_REJECT_NONE = 0U,
    BMI088_ACCEL_REJECT_INVALID = 1U << 0,
};

enum Enum_BMI088_SPI_Recovery_Reason : uint8_t
{
    BMI088_SPI_RECOVERY_NONE = 0U,
    BMI088_SPI_RECOVERY_ACCEL_TIMEOUT = 1U << 0,
    BMI088_SPI_RECOVERY_GYRO_TIMEOUT = 1U << 1,
    BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT = 1U << 2,
    BMI088_SPI_RECOVERY_HAL_ERROR = 1U << 3,
    BMI088_SPI_RECOVERY_ACCEL_START_FAILURE = 1U << 4,
    BMI088_SPI_RECOVERY_GYRO_START_FAILURE = 1U << 5,
    BMI088_SPI_RECOVERY_TEMPERATURE_START_FAILURE = 1U << 6,
};

struct Struct_BMI088_VQF_Config
{
    ///< VQF姿态修正、零偏估计和静止检测参数。
    Struct_VQF_Parameter Parameter;
    ///< 陀螺仪名义更新周期，单位s；当前2 kHz采样对应0.0005 s。
    float Gyro_D_T = 0.0005f;
    ///< 加速度计名义更新周期，单位s；当前250 Hz采样对应0.004 s。
    float Accel_D_T = 0.004f;
    ///< 初始化或 VQF 复位后首帧有效重力对齐时，是否通过绕世界 Z 轴旋转将初始 Yaw 归 0。
    bool Zero_Initial_Yaw_On_Reset = false;
};

struct Struct_BMI088_Calibration
{
    ///< 加速度计 3x3 校正矩阵（行优先，无量纲）；默认单位阵。
    float Accel_Affine[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f};
    ///< 加速度计零偏，单位 g，按 (Affine * a / g + Bias) * g 叠加；默认全 0。
    float Accel_Bias_G[3] = {0.0f, 0.0f, 0.0f};
    ///< 陀螺仪固定零偏补偿，单位 rad/s，按 gyro + offset 叠加；默认全 0。
    float Gyro_Zero_Offset[3] = {0.0f, 0.0f, 0.0f};
};

struct Struct_BMI088_Health_Snapshot
{
    uint64_t Published_At_Us;
    uint32_t SPI2_Error_Counter;
    uint32_t SPI_Transfer_Timeout_Counter;
    uint32_t SPI_Recovery_Counter;
    uint32_t Gyro_Queue_Drop_Count;
    uint32_t Gyro_FIFO_Overrun_Count;
    uint32_t Gyro_Outlier_Counter;
    uint32_t Accel_Update_Rejected_Counter;
    uint32_t Timestamp_Anomaly_Counter;
    uint32_t VQF_Reset_Counter;
};

struct Struct_BMI088_Euler_Telemetry
{
    volatile float Yaw_rad;
    volatile float Pitch_rad;
    volatile float Roll_rad;
};

class Class_BMI088
{
  public:
    Class_BMI088_Accel BMI088_Accel;
    Class_BMI088_Gyro BMI088_Gyro;

    /**
     * @brief 设置BMI088内部VQF的初始化配置
     * @param config VQF参数和传感器名义更新周期
     * @note 必须在Init()之前调用；初始化完成后的设置不会生效。
     */
    void Set_VQF_Config(const Struct_BMI088_VQF_Config &config);
    /**
     * @brief 设置 BMI088 传感器级固定标定参数
     * @param calibration 加速度计仿射阵、零偏及陀螺仪固定零偏
     * @return true 参数有效并已写入；false 初始化已完成或参数无效
     * @note 必须在 Init() 之前调用；与温控加热开关独立，默认单位阵/零偏。
     * @author zzm
     */
    bool Set_Calibration(const Struct_BMI088_Calibration &calibration);
    /**
     * @brief 设置传感器坐标系到车体坐标系的固定安装旋转矩阵 R_mount
     * @param rotation_matrix 3x3 右手正交旋转矩阵（R^T * R = I 且 det(R) = +1）
     * @return true 参数有效并已写入；false 初始化已完成或不是有效右手旋转矩阵
     * @note 必须在 Init() 之前调用，将同时作用于校准后的加速度计与陀螺仪输入。
     * @author zzm
     */
    bool Set_Mount_Rotation(const Class_Matrix_f32<3, 3> &rotation_matrix);
    bool Init();
    bool Is_Initialized() const
    {
        return Init_Finished_Flag;
    }
    void Calculate();
    void Publish_Health_And_Telemetry();
    // 同时读取最近发布的诊断和最新样本时间，两者都就绪时返回 true。
    bool Get_Health_Snapshot(Struct_BMI088_Health_Snapshot &snapshot, uint64_t &sample_us) const;
    const Struct_BMI088_Euler_Telemetry &Get_Euler_Telemetry() const
    {
        return Euler_Telemetry;
    }

    void SPI_RxCpltCallback();
    void EXTI_Flag_Callback(uint16_t gpio_pin);
    void TIM_128ms_Calculate_PeriodElapsedCallback();
    void TIM_1ms_Service_PeriodElapsedCallback();
    /**
     * @brief 仲裁加速度计、陀螺仪和温度的 SPI 请求。
     * @param allow_recovery 任务可传 true 执行超时和错误恢复。中断使用默认值，由任务接续恢复。
     * @author zzm
     */
    void BMI088_Service_Transfer(bool allow_recovery = false);

    inline Class_Matrix_f32<3, 1> Get_Original_Accel() const;
    inline Class_Matrix_f32<3, 1> Get_Original_Gyro() const;
    inline Class_Matrix_f32<3, 1> Get_Fixed_Corrected_Gyro() const;
    inline Class_Matrix_f32<3, 1> Get_Fixed_Gyro_Offset() const;
    inline Struct_BMI088_Calibration Get_Calibration() const;
    inline Class_Matrix_f32<3, 3> Get_Mount_Rotation() const;
    inline Class_Matrix_f32<3, 1> Get_Euler_Angle() const;
    inline Class_Matrix_f32<3, 3> Get_Rotation_Matrix() const;
    inline Class_Matrix_f32<4, 1> Get_Axis_Angle() const;
    inline Class_Quaternion_f32 Get_Quaternion() const;
    inline Class_Matrix_f32<3, 1> Get_Accel_Body() const;
    inline Class_Matrix_f32<3, 1> Get_Gyro_Body() const;
    inline Class_Matrix_f32<3, 1> Get_Accel() const;
    inline Class_Matrix_f32<3, 1> Get_Gyro() const;

    inline float Get_Accel_Norm() const;
    inline uint32_t Get_Accel_Update_Result() const;
    inline uint32_t Get_Accel_Update_Rejected_Counter() const;
    inline uint32_t Get_Accel_Update_Attempt_Counter() const;
    inline uint32_t Get_SPI_Recovery_Counter() const;
    inline uint32_t Get_SPI_Transfer_Timeout_Counter() const;
    inline uint32_t Get_SPI_Accel_Timeout_Counter() const;
    inline uint32_t Get_SPI_Gyro_Timeout_Counter() const;
    inline uint32_t Get_SPI_Temperature_Timeout_Counter() const;
    inline uint8_t Get_SPI_Recovery_Last_Reason() const;
    inline uint32_t Get_Sensor_Ready_Gap_Counter() const;
    inline uint32_t Get_Timestamp_Anomaly_Counter() const;
    inline float Get_D_T() const;
    inline uint64_t Get_Calculating_Time() const;
    inline uint64_t Get_Last_Sample_Timestamp_Us() const;

    inline uint32_t Get_VQF_Reset_Counter() const;
    inline Class_Matrix_f32<3, 1> Get_VQF_Gyro_Bias() const;
    inline float Get_VQF_Gyro_Bias_Sigma() const;
    inline bool Get_VQF_Rest_Detected() const;
    inline Class_Matrix_f32<2, 1> Get_VQF_Relative_Rest_Deviation() const;
    inline float Get_VQF_Accel_Correction_Rate() const;

  protected:
    template <typename Data_Type>
    inline Data_Type Get_Atomic_Copy(const Data_Type &source) const;

    Struct_SPI_Manage_Object *SPI_Manage_Object = nullptr;

    static constexpr uint32_t TRANSFERING_TIMEOUT = 1000U;
    static constexpr uint32_t RECOVERY_RETRY_INTERVAL_US = 10000U;
    static constexpr float D_T_TIMEOUT_THRESHOLD = 0.1f;
    static constexpr uint32_t PUBLICATION_INTERVAL_US = 5000;

    Struct_BMI088_Calibration Calibration;
    Class_Matrix_f32<3, 3> Matrix_Mount_Rotation = Namespace_ALG_Matrix::Identity<3, 3>();
    Class_Matrix_f32<3, 3> Matrix_Accel_Transform = Namespace_ALG_Matrix::Identity<3, 3>();
    Class_Matrix_f32<3, 1> Vector_Accel_Bias_Body_G;
    Class_Matrix_f32<3, 1> Vector_Gyro_Zero_Offset;

    Struct_BMI088_VQF_Config VQF_Config;
    uint64_t Accel_Interval_Us = 4000U;
    Class_Filter_VQF Filter_VQF;
    Class_Quaternion_f32 Quaternion_Yaw_Alignment;
    bool Yaw_Alignment_Pending = false;
    uint32_t VQF_Reset_Counter = 0U;
    uint64_t VQF_Pre_Timestamp = 0U;
    Struct_BMI088_Health_Snapshot Health_Snapshot = {};
    bool Health_Snapshot_Valid = false;
    Struct_BMI088_Euler_Telemetry Euler_Telemetry = {};

    enum Enum_BMI088_Sensor : uint8_t
    {
        BMI088_SENSOR_ACCEL,
        BMI088_SENSOR_GYRO,
        BMI088_SENSOR_TEMPERATURE,
        BMI088_SENSOR_COUNT,
    };

    enum Enum_BMI088_SPI_State : uint8_t
    {
        BMI088_SPI_STATE_IDLE,
        BMI088_SPI_STATE_STARTING,
        BMI088_SPI_STATE_COMPLETED_DURING_START,
        BMI088_SPI_STATE_IN_FLIGHT,
        BMI088_SPI_STATE_RECOVERING,
        BMI088_SPI_STATE_RECOVERY_PENDING,
    };

    volatile bool Init_Finished_Flag = false;
    Enum_BMI088_SPI_State SPI_State = BMI088_SPI_STATE_IDLE;
    Enum_BMI088_Sensor Active_Sensor = BMI088_SENSOR_ACCEL;
    uint8_t Next_Sensor = 0U;
    uint64_t Ready_Timestamps[BMI088_SENSOR_COUNT] = {};
    uint64_t Active_Ready_Timestamp = 0U;
    uint32_t SPI_State_Since_Low32 = 0U;
    uint64_t Accel_Update_Timestamp = 0U;
    uint64_t Accel_Update_Ready_Timestamp = 0U;
    uint64_t Gyro_FIFO_Last_Fallback_Poll_Timestamp = 0U;

    Class_Matrix_f32<3, 1> Vector_Pending_Accel;
    uint64_t Pending_Accel_Timestamp = 0U;
    bool Accel_Observation_Pending = false;
    bool Pending_Accel_Valid = false;

    float D_T = 0.0005f;
    Class_Matrix_f32<3, 1> Vector_Original_Accel;
    Class_Matrix_f32<3, 1> Vector_Original_Gyro;
    Class_Matrix_f32<3, 1> Vector_Fixed_Corrected_Gyro;
    Class_Matrix_f32<3, 1> Vector_Euler_Angle;
    Class_Matrix_f32<3, 3> Matrix_Rotation;
    Class_Matrix_f32<4, 1> Vector_Axis_Angle;
    Class_Quaternion_f32 Quarternion;
    Class_Matrix_f32<3, 1> Vector_Accel_Body;
    Class_Matrix_f32<3, 1> Vector_Gyro_Body;
    Class_Matrix_f32<3, 1> Vector_Accel;
    Class_Matrix_f32<3, 1> Vector_Gyro;

    float Accel_Norm = 0.0f;
    uint32_t Accel_Update_Result = 0U;
    uint32_t Accel_Update_Attempt_Counter = 0U;
    uint32_t Accel_Update_Rejected_Counter = 0U;

    uint32_t SPI_Recovery_Counter = 0U;
    uint32_t SPI_Transfer_Timeout_Counter = 0U;
    uint32_t SPI_Accel_Timeout_Counter = 0U;
    uint32_t SPI_Gyro_Timeout_Counter = 0U;
    uint32_t SPI_Temperature_Timeout_Counter = 0U;
    uint8_t SPI_Recovery_Pending_Reason =
        BMI088_SPI_RECOVERY_NONE;
    uint8_t SPI_Recovery_Last_Reason = BMI088_SPI_RECOVERY_NONE;
    uint32_t Sensor_Ready_Gap_Counter = 0U;
    uint32_t Timestamp_Anomaly_Counter = 0U;
    uint64_t Calculating_Time = 0U;

    void Update_Sensor_Transform_Cache();
    void Reset_Yaw_Alignment();
    void BMI088_Recover_SPI(uint8_t reason);
    void Mark_Ready(Enum_BMI088_Sensor sensor, uint64_t timestamp, bool replace = true);
    void Set_Accel_Update_Result(bool accepted,
                                 uint8_t reject_reason);
};

extern Class_BMI088 BSP_BMI088;

/* Exported functions --------------------------------------------------------*/

template <typename Data_Type>
inline Data_Type Class_BMI088::Get_Atomic_Copy(const Data_Type &source) const
{
    const uint32_t primask = SYS_Enter_Critical();
    const Data_Type data = source;
    SYS_Exit_Critical(primask);
    return data;
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Original_Accel() const
{
    return Get_Atomic_Copy(Vector_Original_Accel);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Original_Gyro() const
{
    return Get_Atomic_Copy(Vector_Original_Gyro);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Fixed_Corrected_Gyro() const
{
    return Get_Atomic_Copy(Vector_Fixed_Corrected_Gyro);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Fixed_Gyro_Offset() const
{
    return Vector_Gyro_Zero_Offset;
}

inline Struct_BMI088_Calibration Class_BMI088::Get_Calibration() const
{
    return Calibration;
}

inline Class_Matrix_f32<3, 3> Class_BMI088::Get_Mount_Rotation() const
{
    return Matrix_Mount_Rotation;
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Euler_Angle() const
{
    return Get_Atomic_Copy(Vector_Euler_Angle);
}

inline Class_Matrix_f32<3, 3> Class_BMI088::Get_Rotation_Matrix() const
{
    return Get_Atomic_Copy(Matrix_Rotation);
}

inline Class_Matrix_f32<4, 1> Class_BMI088::Get_Axis_Angle() const
{
    return Get_Atomic_Copy(Vector_Axis_Angle);
}

inline Class_Quaternion_f32 Class_BMI088::Get_Quaternion() const
{
    return Get_Atomic_Copy(Quarternion);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Accel_Body() const
{
    return Get_Atomic_Copy(Vector_Accel_Body);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Gyro_Body() const
{
    return Get_Atomic_Copy(Vector_Gyro_Body);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Accel() const
{
    return Get_Atomic_Copy(Vector_Accel);
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_Gyro() const
{
    return Get_Atomic_Copy(Vector_Gyro);
}

inline float Class_BMI088::Get_Accel_Norm() const
{
    return Accel_Norm;
}

inline uint32_t Class_BMI088::Get_Accel_Update_Result() const
{
    return Accel_Update_Result;
}

inline uint32_t Class_BMI088::Get_Accel_Update_Rejected_Counter() const
{
    return Accel_Update_Rejected_Counter;
}

inline uint32_t Class_BMI088::Get_Accel_Update_Attempt_Counter() const
{
    return Accel_Update_Attempt_Counter;
}

inline uint32_t Class_BMI088::Get_SPI_Recovery_Counter() const
{
    return SPI_Recovery_Counter;
}

inline uint32_t Class_BMI088::Get_SPI_Transfer_Timeout_Counter() const
{
    return SPI_Transfer_Timeout_Counter;
}

inline uint32_t Class_BMI088::Get_SPI_Accel_Timeout_Counter() const
{
    return SPI_Accel_Timeout_Counter;
}

inline uint32_t Class_BMI088::Get_SPI_Gyro_Timeout_Counter() const
{
    return SPI_Gyro_Timeout_Counter;
}

inline uint32_t Class_BMI088::Get_SPI_Temperature_Timeout_Counter() const
{
    return SPI_Temperature_Timeout_Counter;
}

inline uint8_t Class_BMI088::Get_SPI_Recovery_Last_Reason() const
{
    return SPI_Recovery_Last_Reason;
}

inline uint32_t Class_BMI088::Get_Sensor_Ready_Gap_Counter() const
{
    return Sensor_Ready_Gap_Counter;
}

inline uint32_t Class_BMI088::Get_Timestamp_Anomaly_Counter() const
{
    return Timestamp_Anomaly_Counter;
}

inline float Class_BMI088::Get_D_T() const
{
    return D_T;
}

inline uint64_t Class_BMI088::Get_Last_Sample_Timestamp_Us() const
{
    return Get_Atomic_Copy(VQF_Pre_Timestamp);
}

inline uint64_t Class_BMI088::Get_Calculating_Time() const
{
    return Get_Atomic_Copy(Calculating_Time);
}

inline uint32_t Class_BMI088::Get_VQF_Reset_Counter() const
{
    return VQF_Reset_Counter;
}

inline Class_Matrix_f32<3, 1> Class_BMI088::Get_VQF_Gyro_Bias() const
{
    const uint32_t primask = SYS_Enter_Critical();
    const Class_Matrix_f32<3, 1> bias = Filter_VQF.Get_Bias_Estimate();
    SYS_Exit_Critical(primask);
    return bias;
}

inline float Class_BMI088::Get_VQF_Gyro_Bias_Sigma() const
{
    return Filter_VQF.Get_Bias_Sigma();
}

inline bool Class_BMI088::Get_VQF_Rest_Detected() const
{
    return Filter_VQF.Get_Rest_Detected();
}

inline Class_Matrix_f32<2, 1> Class_BMI088::Get_VQF_Relative_Rest_Deviation() const
{
    const uint32_t primask = SYS_Enter_Critical();
    const Class_Matrix_f32<2, 1> deviation =
        Filter_VQF.Get_Relative_Rest_Deviation();
    SYS_Exit_Critical(primask);
    return deviation;
}

inline float Class_BMI088::Get_VQF_Accel_Correction_Rate() const
{
    return Filter_VQF.Get_Last_Accel_Correction_Rate();
}

#ifdef __cplusplus
extern "C"
{
#endif

    void BMI088_TIM_128ms_Calculate_PeriodElapsedCallback();
    void BMI088_TIM_1ms_Service_PeriodElapsedCallback();

#ifdef __cplusplus
}
#endif

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
