/** @file bsp_bmi088.h @author zzm @brief Stable sensor fixture. */
#ifndef BSP_BMI088_H
#define BSP_BMI088_H
#include "alg_matrix.h"
struct Struct_BMI088_Euler_Telemetry { float Yaw_rad, Pitch_rad, Roll_rad; };
struct Struct_BMI088_Calibration { float Accel_Bias_G[3], Gyro_Zero_Offset[3]; };
struct Class_IMU
{
    Struct_BMI088_Euler_Telemetry Euler = {1, 0, -1};
    bool Is_Initialized() const { return true; }
    const Struct_BMI088_Euler_Telemetry &Get_Euler_Telemetry() const { return Euler; }
    Struct_BMI088_Calibration Get_Calibration() const { return {{1, 2, 3}, {4, 5, 6}}; }
    Class_Matrix_f32<3, 3> Get_Mount_Rotation() const
    {
        Class_Matrix_f32<3, 3> m;
        m[0][0] = m[1][1] = m[2][2] = 1;
        return m;
    }
};
inline Class_IMU BSP_BMI088;
#endif
