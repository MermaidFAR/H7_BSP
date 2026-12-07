/**
 * @file sys_imu.h
 * @author zzm
 * @brief IMU系统级参数配置入口
 * @version 1.0
 * @date 2026-08-12
 *
 * @details
 * 本模块只集中设置整机使用的IMU参数，不执行传感器初始化、数据采集或姿态解算。
 * 具体功能仍由Class_BMI088和VQF算法类完整实现。
 */

#ifndef SYS_IMU_H
#define SYS_IMU_H

/* Includes ------------------------------------------------------------------*/

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 将整机选定的VQF参数写入BMI088
 *
 * @details
 * 必须在Class_BMI088::Init()之前调用。该函数只写入配置，便于在一个位置调整
 * 采样周期、姿态修正速度、零偏估计和静止判定策略。
 *
 * 此处配置的是 VQF 的两个离散步长。陀螺积分和抽取后的加速度修正具有各自的更新频率。
 * \f[
 * \begin{aligned}
 * T_g&=0.0005\,\mathrm{s},\qquad f_g=1/T_g=2000\,\mathrm{Hz} \\
 * T_a&=0.004\,\mathrm{s},\qquad f_a=1/T_a=250\,\mathrm{Hz}
 * \end{aligned}
 * \f]
 */
void System_IMU_Configure();

#endif
