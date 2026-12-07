/**
 * @file alg_filter_vqf.h
 * @author zzm
 * @brief VQF姿态滤波器
 * @version 1.0
 * @date 2026-08-12
 *
 * SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
 * SPDX-FileCopyrightText: 2026 zzm
 * SPDX-License-Identifier: MIT
 */

#ifndef ALG_FILTER_VQF_H
#define ALG_FILTER_VQF_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"
#include "alg_quaternion.h"

#include <cstdint>

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief VQF参数
 */
struct Struct_VQF_Parameter
{
    ///< 加速度重力方向修正的时间常数，单位s；越大越平滑、收敛越慢。
    float Tau_Accel = 3.0f;
    ///< 是否在运动状态下利用重力方向约束估计陀螺仪零偏。
    bool Motion_Bias_Estimation_Enable = true;
    ///< 是否在静止确认后利用低通角速度估计陀螺仪零偏。
    bool Rest_Bias_Estimation_Enable = true;
    ///< 启动时零偏估计的标准差，单位deg/s；越大允许初期调整越快。
    float Bias_Sigma_Init_Deg_S = 0.5f;
    ///< 零偏协方差的遗忘时间，单位s；越大则长期估计越稳定。
    float Bias_Forgetting_Time = 100.0f;
    ///< 零偏估计和观测残差的绝对限幅，单位deg/s。
    float Bias_Clip_Deg_S = 2.0f;
    ///< 运动状态下零偏观测的标准差，单位deg/s；越小权重越高。
    float Bias_Sigma_Motion_Deg_S = 0.1f;
    ///< 运动时重力轴方向的观测权重因子；越小越不信任该方向的估计。
    float Bias_Vertical_Forgetting_Factor = 0.0001f;
    ///< 静止状态下零偏观测的标准差，单位deg/s；越小权重越高。
    float Bias_Sigma_Rest_Deg_S = 0.03f;
    ///< 连续满足门限后判定静止的最短时间，单位s。
    float Rest_Min_Time = 1.5f;
    ///< 静止检测陀螺仪与加速度计低通滤波的时间常数，单位s。
    float Rest_Filter_Tau = 0.5f;
    ///< 静止检测允许的陀螺仪高频残差，单位deg/s。
    float Rest_Threshold_Gyro_Deg_S = 2.0f;
    ///< 静止检测允许的加速度高频残差，单位m/s^2。
    float Rest_Threshold_Accel = 0.5f;
};

/**
 * @brief Reusable, 6D VQF姿态滤波器
 */
class Class_Filter_VQF
{
  public:
    /**
     * @brief 初始化VQF参数和滤波状态
     * @param parameter 姿态修正、零偏估计和静止检测参数
     * @param gyro_d_t 陀螺仪更新周期，单位s
     * @param accel_d_t 加速度计更新周期，单位s
     */
    void Init(const Struct_VQF_Parameter &parameter,
              float gyro_d_t,
              float accel_d_t);

    void Reset();

    /**
     * 令 \f$ \omega=g-\hat b,\ n=\|\omega\|,\ h=n\,\mathrm{Gyro\_D\_T}/2 \f$。当 \f$ n>10^{-9} \f$ 时右乘角增量，四元数按 w、x、y、z 存储。
     * \f[
     * \begin{aligned}
     * \delta q&=(\cos h,\ \omega\sin(h)/n) \\
     * q_g^+&=\operatorname{normalize}(q_g\otimes\delta q)
     * \end{aligned}
     * \f]
     */
    void Update_Gyro(const Class_Matrix_f32<3, 1> &gyro);

    /**
     * 先在陀螺积分坐标系低通，再用加速度四元数旋转并归一化得到单位方向 n。
     * \f[
     * \begin{aligned}
     * v&=R(q_a)\operatorname{LPF}(R(q_g)a),\qquad n=v/\|v\| \\
     * w&=\sqrt{\min(1,\max(0,(1+n_z)/2))} \\
     * c&=\begin{cases}
     * (w,n_y/(2w),-n_x/(2w),0),&w>10^{-6}\\
     * (0,1,0,0),&w\le10^{-6}
     * \end{cases} \\
     * q_a^+&=\operatorname{normalize}(c\otimes q_a)
     * \end{aligned}
     * \f]
     * 融合输出为 \f$ q_{6D}=\operatorname{normalize}(q_a^+\otimes q_g) \f$。若 v 的模非有限或不超过 \f$ 10^{-9} \f$，校正速率置零并返回。正常更新时速率为
     * \f[
     * \omega_c=\arccos(\min(1,\max(-1,n_z)))/T_a,\qquad T_a=\mathrm{Accel\_D\_T}
     * \f]
     */
    void Update_Accel(const Class_Matrix_f32<3, 1> &accel);

    /**
     * @brief 设置外部提供的零偏初值
     * @param bias 陀螺仪零偏，单位rad/s
     * @param sigma 估计标准差，单位rad/s；负值表示保持当前协方差
     */
    void Set_Bias_Estimate(const Class_Matrix_f32<3, 1> &bias,
                           float sigma = -1.0f);

    /**
     * @brief 独立开关运动状态和静止状态的在线零偏估计
     */
    void Set_Bias_Estimation_Enable(bool motion_enable,
                                    bool rest_enable);

    inline bool Get_Initialized_Flag() const;

    inline Class_Quaternion_f32 Get_Quaternion_3D() const;

    inline Class_Quaternion_f32 Get_Quaternion_6D() const;

    inline Class_Matrix_f32<3, 1> Get_Bias_Estimate() const;

    /**
     * 由协方差绝对行和上界换算到 rad/s。
     * \f[
     * \sigma_b=\frac{\pi}{18000}\sqrt{\min(P_0,\max_i\sum_j|P_{ij}|)}
     * \f]
     */
    float Get_Bias_Sigma() const;

    inline bool Get_Rest_Detected() const;

    /**
     * 陀螺门限换算到 rad/s，加速度门限与测量同单位。分母非正时该分量返回 0。
     * \f[
     * d_g=\|g-\bar g\|/t_g,\qquad d_a=\|a-\bar a\|/t_a
     * \f]
     * 静止检测启用时，任一平方残差达到对应门限平方即清零计时；低通角速度任一分量的绝对值超过零偏限幅也清零。加速度残差合格时按 Accel_D_T 累计至 Rest_Min_Time。
     */
    inline Class_Matrix_f32<2, 1> Get_Relative_Rest_Deviation() const;

    inline float Get_Last_Accel_Correction_Rate() const;

    inline Class_Matrix_f32<3, 1> Get_Last_Corrected_Gyro() const;

  protected:
    /* 初始化相关常量 --------------------------------------------------------*/

    Struct_VQF_Parameter Parameter;
    float Gyro_D_T = 0.0005f;
    float Accel_D_T = 0.004f;

    double Accel_Low_Pass_B[3] = {};
    double Accel_Low_Pass_A[2] = {};
    double Rest_Gyro_Low_Pass_B[3] = {};
    double Rest_Gyro_Low_Pass_A[2] = {};
    double Rest_Accel_Low_Pass_B[3] = {};
    double Rest_Accel_Low_Pass_A[2] = {};

    float Bias_Covariance_Init = 0.0f;
    float Bias_Process_Noise = 0.0f;
    float Bias_Motion_Noise = 0.0f;
    float Bias_Vertical_Noise = 0.0f;
    float Bias_Rest_Noise = 0.0f;

    /* 内部变量 --------------------------------------------------------------*/

    bool Initialized_Flag = false;
    Class_Quaternion_f32 Gyro_Quaternion;
    Class_Quaternion_f32 Accel_Quaternion;

    Class_Matrix_f32<3, 1> Last_Accel_Low_Pass;
    double Accel_Low_Pass_State[6] = {};
    float Last_Accel_Correction_Rate = 0.0f;

    Class_Matrix_f32<3, 1> Bias_Estimate;
    Class_Matrix_f32<3, 3> Bias_Covariance;
    double Motion_Rotation_Low_Pass_State[18] = {};
    double Motion_Bias_Low_Pass_State[4] = {};

    bool Rest_Detected = false;
    double Rest_Time = 0.0f;
    float Rest_Gyro_Squared_Deviation = 0.0f;
    float Rest_Accel_Squared_Deviation = 0.0f;
    Class_Matrix_f32<3, 1> Rest_Last_Gyro_Low_Pass;
    Class_Matrix_f32<3, 1> Rest_Last_Accel_Low_Pass;
    double Rest_Gyro_Low_Pass_State[6] = {};
    double Rest_Accel_Low_Pass_State[6] = {};

    Class_Matrix_f32<3, 1> Last_Corrected_Gyro;

    /* 内部函数 --------------------------------------------------------------*/

    /**
     * 令 \f$ T_a=\mathrm{Accel\_D\_T} \f$，各 σ 配置单位为 deg/s，协方差使用百分之一 deg/s 的平方。
     * \f[
     * \begin{aligned}
     * P_0&=(100\sigma_{\rm init})^2,\qquad V=100T_a/T_{\rm forget} \\
     * C_i&=(100\sigma_i)^2,\qquad W_i=C_i^2/V+C_i,\quad i\in\{\rm motion,rest\} \\
     * W_z&=W_{\rm motion}/\max(F_{\rm vertical},10^{-10})
     * \end{aligned}
     * \f]
     */
    void Calculate_Coefficient();

    /**
     * 静止且启用静止估计时取 \f$ H=I,\ e=\bar g-\hat b,\ W=W_{\rm rest}I \f$。运动分支令 R 为校正后的 6D 旋转，n 为本拍校正前的单位重力方向。
     * \f[
     * \begin{aligned}
     * H&=\operatorname{LPF}(R),\qquad l=\operatorname{LPF}((R\hat b)_{xy}) \\
     * e&=(l_x-n_y/T_a,\ l_y+n_x/T_a,\ 0)^T-H\hat b \\
     * W&=\operatorname{diag}(W_{\rm motion},W_{\rm motion},W_z)
     * \end{aligned}
     * \f]
     * 各对角元小于初始协方差时先加过程噪声 V，得到先验 P。Π 表示按 Bias_Clip_Deg_S 换算成 rad/s 后逐轴对称限幅。
     * \f[
     * \begin{aligned}
     * K&=PH^T(HPH^T+W)^{-1} \\
     * \hat b^+&=\Pi(\hat b+K\Pi(e)),\qquad P^+=P-KHP
     * \end{aligned}
     * \f]
     */
    void Update_Bias(const Class_Matrix_f32<3, 1> &accel_earth);

    static bool Vector_Is_Valid(const Class_Matrix_f32<3, 1> &vector);

    static Class_Quaternion_f32 Normalize_Quaternion(
        const Class_Quaternion_f32 &quaternion);

    /**
     * 低通时间常数小于半个采样周期时直通。否则根据时间常数预畸变，并归一化系数。
     * \f[
     * \begin{aligned}
     * f_c&=\sqrt{2}/(2\pi\tau),\qquad c=\tan(\pi f_c T) \\
     * D&=1+\sqrt{2}c+c^2 \\
     * (b_0,b_1,b_2)&=(1,2,1)c^2/D \\
     * (a_0,a_1)&=(2(c^2-1),1-\sqrt2 c+c^2)/D
     * \end{aligned}
     * \f]
     */
    static void Calculate_Filter_Coefficient(float tau,
                                             float d_t,
                                             double b[3],
                                             double a[2]);

    static void Reset_Filter_State(uint32_t length,
                                   double state[]);

    /**
     * 启动时逐分量输出累计平均，样本数乘采样周期达到 τ 后以该均值初始化二阶滤波器。随后每个分量使用两项延迟状态。
     * \f[
     * \begin{aligned}
     * y&=b_0x+s_0 \\
     * s_0^+&=b_1x-a_0y+s_1,\qquad s_1^+=b_2x-a_1y
     * \end{aligned}
     * \f]
     */
    static void Filter_Vector(const float input[],
                              uint32_t length,
                              float tau,
                              float d_t,
                              const double b[3],
                              const double a[2],
                              double state[],
                              float output[]);

    static bool Inverse_Matrix_3x3(const Class_Matrix_f32<3, 3> &input,
                                   Class_Matrix_f32<3, 3> &output);
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

inline bool Class_Filter_VQF::Get_Initialized_Flag() const
{
    return (Initialized_Flag);
}

inline Class_Quaternion_f32 Class_Filter_VQF::Get_Quaternion_3D() const
{
    return (Gyro_Quaternion);
}

inline Class_Quaternion_f32 Class_Filter_VQF::Get_Quaternion_6D() const
{
    return (Normalize_Quaternion(Accel_Quaternion * Gyro_Quaternion));
}

inline Class_Matrix_f32<3, 1> Class_Filter_VQF::Get_Bias_Estimate() const
{
    return (Bias_Estimate);
}

inline bool Class_Filter_VQF::Get_Rest_Detected() const
{
    return (Rest_Detected);
}

inline Class_Matrix_f32<2, 1> Class_Filter_VQF::Get_Relative_Rest_Deviation() const
{
    Class_Matrix_f32<2, 1> result;
    const float gyro_threshold = Parameter.Rest_Threshold_Gyro_Deg_S * PI / 180.0f;
    result[0][0] = gyro_threshold > 0.0f
                       ? sqrtf(Rest_Gyro_Squared_Deviation) / gyro_threshold
                       : 0.0f;
    result[1][0] = Parameter.Rest_Threshold_Accel > 0.0f
                       ? sqrtf(Rest_Accel_Squared_Deviation) /
                             Parameter.Rest_Threshold_Accel
                       : 0.0f;
    return (result);
}

inline float Class_Filter_VQF::Get_Last_Accel_Correction_Rate() const
{
    return (Last_Accel_Correction_Rate);
}

inline Class_Matrix_f32<3, 1> Class_Filter_VQF::Get_Last_Corrected_Gyro() const
{
    return (Last_Corrected_Gyro);
}

#endif
