#ifndef HIL_BSP_BMI088_H
#define HIL_BSP_BMI088_H

#include <cstdint>

struct Struct_BMI088_Health_Snapshot
{
    uint64_t Published_At_Us;
    uint32_t SPI2_Error_Counter, SPI_Transfer_Timeout_Counter, SPI_Recovery_Counter;
    uint32_t Gyro_Queue_Drop_Count, Gyro_FIFO_Overrun_Count, Gyro_Outlier_Counter;
    uint32_t Accel_Update_Rejected_Counter, Timestamp_Anomaly_Counter, VQF_Reset_Counter;
};

struct Hil_IMU
{
    bool Is_Initialized() const { return true; }
    bool Get_Health_Snapshot(Struct_BMI088_Health_Snapshot &snapshot, uint64_t &sample_us) const;
};
inline Hil_IMU BSP_BMI088;
#endif
