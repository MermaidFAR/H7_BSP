/**
 * @file alg_filter_polynomial.cpp
 * @author zzm
 * @brief 固定周期标量多项式滤波与微分
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_polynomial.h"

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 生成窗口末端的等权最小二乘系数, 成功后清空历史
 *
 * 在对称坐标 \f$u_i = i - h\f$（\f$h = (N-1)/2\f$）上构造 0~3 阶离散正交基
 * \f$\phi_0(u)=1,\ \phi_1(u)=u,\ \phi_2(u)=u^2-\mu_2,\ \phi_3(u)=u^3-\gamma_3 u\f$，
 * 其中 \f$\mu_2 = \frac{N^2-1}{12},\ \gamma_3 = \frac{3N^2-7}{20}\f$，在窗口末端 \f$u=h\f$ 计算各阶导数权重：
 * \f[
 * c_{d,i} = \Delta t^{-d} \sum_{m=d}^{p} \frac{\phi_m^{(d)}(h)\,\phi_m(u_i)}{S_m}, \qquad d = 0, \dots, p
 * \f]
 *
 * @param window_size 样本数, 大于拟合阶数且不超过33
 * @param d_t 采样周期, 单位s, 正常有限正数
 * @param polynomial_order 拟合阶数, 0~3
 * @return 参数及有效导数系数可由float表示时为true; 失败保留原状态
 */
bool Class_Filter_Polynomial::Init(uint32_t window_size, float d_t,
                                   uint32_t polynomial_order)
{
    if (polynomial_order > 3 || window_size <= polynomial_order ||
        window_size > FILTER_POLYNOMIAL_MAX_WINDOW_SIZE ||
        Basic_Math_Is_Invalid_Float(d_t) || d_t <= 0.0f)
    {
        return (false);
    }

    float coefficient[4][FILTER_POLYNOMIAL_MAX_WINDOW_SIZE] = {};
    float coefficient_max[4] = {};
    double n = window_size;
    double half = (n - 1.0) / 2.0;
    double n_squared = n * n;
    double norm_1 = n * (n_squared - 1.0) / 12.0;
    double mean_2 = (n_squared - 1.0) / 12.0;
    double norm_2 = n * (n_squared - 1.0) * (n_squared - 4.0) / 180.0;
    double projection_3 = (3.0 * n_squared - 7.0) / 20.0;
    double norm_3 = n * (n_squared - 1.0) * (n_squared - 4.0) *
                    (n_squared - 9.0) / 2800.0;
    double sampling_frequency = 1.0 / (double) d_t;

    for (uint32_t i = 0; i < window_size; i++)
    {
        // 对称采样坐标上的离散正交基, 在窗口末端half处求值及求导。
        double u = (double) i - half;
        double value[4] = {1.0 / n, 0.0, 0.0, 0.0};
        if (polynomial_order >= 1)
        {
            double basis = u / norm_1;
            value[0] += half * basis;
            value[1] += basis;
        }
        if (polynomial_order >= 2)
        {
            double basis = (u * u - mean_2) / norm_2;
            value[0] += (half * half - mean_2) * basis;
            value[1] += 2.0 * half * basis;
            value[2] += 2.0 * basis;
        }
        if (polynomial_order >= 3)
        {
            double basis = (u * u * u - projection_3 * u) / norm_3;
            value[0] += (half * half * half - projection_3 * half) * basis;
            value[1] += (3.0 * half * half - projection_3) * basis;
            value[2] += 6.0 * half * basis;
            value[3] += 6.0 * basis;
        }

        double scale = 1.0;
        for (uint32_t derivative = 0; derivative <= polynomial_order; derivative++)
        {
            double scaled = value[derivative] * scale;
            if (fabs(scaled) > (double) FLT_MAX)
            {
                return (false);
            }
            float result = (float) scaled;
            if (Basic_Math_Is_Invalid_Float(result))
            {
                return (false);
            }
            coefficient[derivative][i] = result;
            if (fabsf(result) > coefficient_max[derivative])
            {
                coefficient_max[derivative] = fabsf(result);
            }
            scale *= sampling_frequency;
        }
    }

    for (uint32_t derivative = 0; derivative <= polynomial_order; derivative++)
    {
        if (coefficient_max[derivative] == 0.0f)
        {
            return (false);
        }
    }

    memcpy(Coefficient, coefficient, sizeof(Coefficient));
    Window_Size = window_size;
    Polynomial_Order = polynomial_order;
    Reset();
    return (true);
}

/**
 * @brief 清空窗口计数, 原量对齐到给定值, 导数清零; 不创建虚构历史样本
 */
void Class_Filter_Polynomial::Reset(float value)
{
    Now = value;
    Out[0] = value;
    Out[1] = 0.0f;
    Out[2] = 0.0f;
    Out[3] = 0.0f;
    Signal_Flag = 0;
    Sample_Count = 0;
}

/**
 * @brief 写入新样本并在满窗后按差值乘加更新 0~p 阶导数估计
 *
 * 利用 \f$\sum_i c_{0,i}=1\f$ 与 \f$\sum_i c_{d,i}=0\ (d \ge 1)\f$，以最新样本 \f$x[k]\f$ 为基准做差分累加：
 * \f[
 * \hat{x}^{(d)}[k] = \delta_{d,0}\,x[k] + \sum_{i=0}^{N-1} c_{d,i}\,\bigl(x[k - N + 1 + i] - x[k]\bigr)
 * \f]
 */
void Class_Filter_Polynomial::TIM_Calculate_PeriodElapsedCallback()
{
    if (Window_Size == 0)
    {
        return;
    }

    Input_Signal[Signal_Flag] = Now;
    Signal_Flag++;
    if (Signal_Flag == Window_Size)
    {
        Signal_Flag = 0;
    }
    if (Sample_Count < Window_Size)
    {
        Sample_Count++;
    }

    Out[0] = Now;
    Out[1] = 0.0f;
    Out[2] = 0.0f;
    Out[3] = 0.0f;
    if (Sample_Count < Window_Size)
    {
        return;
    }

    uint32_t coefficient = 0;
    for (uint32_t i = Signal_Flag; i < Window_Size; i++)
    {
        float difference = Input_Signal[i] - Now;
        for (uint32_t derivative = 0; derivative <= Polynomial_Order; derivative++)
        {
            Out[derivative] += Coefficient[derivative][coefficient] * difference;
        }
        coefficient++;
    }
    for (uint32_t i = 0; i < Signal_Flag; i++)
    {
        float difference = Input_Signal[i] - Now;
        for (uint32_t derivative = 0; derivative <= Polynomial_Order; derivative++)
        {
            Out[derivative] += Coefficient[derivative][coefficient] * difference;
        }
        coefficient++;
    }
}
