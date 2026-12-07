/**
 * @file alg_filter_iir.cpp
 * @author zzm
 * @brief IIR滤波器
 * @version 1.1
 * @date 2026-07-31
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_iir.h"

#include <math.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化一阶IIR低通滤波器
 *
 * 匹配极点指数平滑系数（\f$f_c\f$ 限幅至 \f$[0,\ f_s/2]\f$）：
 * \f[
 * \alpha = 1 - \exp\!\left(-\frac{2\pi f_c}{f_s}\right) \in [0, 1]
 * \f]
 *
 * @param cutoff_frequency 截止频率, Hz
 * @param sampling_frequency 采样频率, Hz
 */
void Class_Filter_IIR_First_Order::Init(
    float cutoff_frequency,
    float sampling_frequency)
{
    if (Basic_Math_Is_Invalid_Float(cutoff_frequency) || Basic_Math_Is_Invalid_Float(sampling_frequency) ||
        cutoff_frequency <= 0.0f || sampling_frequency <= 0.0f)
    {
        // 参数无效时旁路滤波器, 避免产生NaN或冻结输出。
        Alpha = 1.0f;
    }
    else
    {
        const float clamped_cutoff_frequency = Basic_Math_Constrain(
            cutoff_frequency,
            0.0f,
            sampling_frequency / 2.0f);

        Alpha = 1.0f - expf(-2.0f * PI * clamped_cutoff_frequency / sampling_frequency);
        Alpha = Basic_Math_Constrain(Alpha, 0.0f, 1.0f);
    }

    Now = 0.0f;
    Out = 0.0f;
    Initialized_Flag = false;
}

/**
 * @brief 执行一次一阶IIR低通滤波
 *
 * \f[
 * y[k] = y[k-1] + \alpha\bigl(x[k] - y[k-1]\bigr)
 * \f]
 */
void Class_Filter_IIR_First_Order::TIM_Calculate_PeriodElapsedCallback()
{
    if (!Initialized_Flag)
    {
        return;
    }

    Out += Alpha * (Now - Out);
}

/**
 * @brief 初始化二阶IIR陷波滤波器
 *
 * 设 \f$\omega_0 = 2\pi f_0 / f_s\f$、\f$\alpha = \sin\omega_0 / (2Q)\f$、\f$a_0 = 1 + \alpha\f$：
 * \f[
 * b_0 = b_2 = \frac{1}{a_0}, \qquad
 * b_1 = a_1 = \frac{-2\cos\omega_0}{a_0}, \qquad
 * a_2 = \frac{1 - \alpha}{a_0}
 * \f]
 *
 * @param center_frequency 陷波中心频率, Hz
 * @param sampling_frequency 采样频率, Hz
 * @param quality_factor 品质因数Q
 */
void Class_Filter_IIR_Second_Order_Notch::Init(
    float center_frequency,
    float sampling_frequency,
    float quality_factor)
{
    B_0 = 1.0f;
    B_1 = 0.0f;
    B_2 = 0.0f;
    A_1 = 0.0f;
    A_2 = 0.0f;

    const bool parameter_valid =
        !Basic_Math_Is_Invalid_Float(center_frequency) &&
        !Basic_Math_Is_Invalid_Float(sampling_frequency) &&
        !Basic_Math_Is_Invalid_Float(quality_factor) &&
        center_frequency > 0.0f &&
        sampling_frequency > 0.0f &&
        center_frequency < sampling_frequency / 2.0f &&
        quality_factor > 0.0f;

    if (parameter_valid)
    {
        const float angular_frequency =
            2.0f * PI * center_frequency / sampling_frequency;
        const float cosine = cosf(angular_frequency);
        const float alpha =
            sinf(angular_frequency) / (2.0f * quality_factor);
        const float inverse_a_0 = 1.0f / (1.0f + alpha);

        B_0 = inverse_a_0;
        B_1 = -2.0f * cosine * inverse_a_0;
        B_2 = inverse_a_0;
        A_1 = B_1;
        A_2 = (1.0f - alpha) * inverse_a_0;
    }

    Now = 0.0f;
    Input_1 = 0.0f;
    Input_2 = 0.0f;
    Output_1 = 0.0f;
    Output_2 = 0.0f;
    Out = 0.0f;
    Initialized_Flag = false;
}

/**
 * @brief 执行一次二阶IIR陷波滤波
 *
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 */
void Class_Filter_IIR_Second_Order_Notch::TIM_Calculate_PeriodElapsedCallback()
{
    if (!Initialized_Flag)
    {
        return;
    }

    const float output = B_0 * Now + B_1 * Input_1 + B_2 * Input_2 -
                         A_1 * Output_1 - A_2 * Output_2;

    if (Basic_Math_Is_Invalid_Float(output))
    {
        Reset(Now);
        return;
    }

    Input_2 = Input_1;
    Input_1 = Now;
    Output_2 = Output_1;
    Output_1 = output;
    Out = output;
}

/**
 * @brief 初始化二阶IIR低通滤波器
 *
 * 设 \f$\omega_0 = 2\pi f_c / f_s\f$、\f$\alpha = \sin\omega_0 / (2Q)\f$、\f$a_0 = 1 + \alpha\f$，
 * 采用半角恒等式 \f$1 - \cos\omega_0 = 2\sin^2(\omega_0/2)\f$ 避免小角相消：
 * \f[
 * b_0 = b_2 = \frac{\sin^2(\omega_0/2)}{a_0}, \qquad
 * b_1 = \frac{2\sin^2(\omega_0/2)}{a_0}, \qquad
 * a_1 = \frac{-2\cos\omega_0}{a_0}, \qquad
 * a_2 = \frac{1 - \alpha}{a_0}
 * \f]
 *
 * @param cutoff_frequency 截止频率, Hz
 * @param sampling_frequency 采样频率, Hz
 * @param quality_factor 品质因数Q
 */
void Class_Filter_IIR_Second_Order_Low_Pass::Init(
    float cutoff_frequency,
    float sampling_frequency,
    float quality_factor)
{
    B_0 = 1.0f;
    B_1 = 0.0f;
    B_2 = 0.0f;
    A_1 = 0.0f;
    A_2 = 0.0f;

    const bool parameter_valid =
        !Basic_Math_Is_Invalid_Float(cutoff_frequency) &&
        !Basic_Math_Is_Invalid_Float(sampling_frequency) &&
        !Basic_Math_Is_Invalid_Float(quality_factor) &&
        cutoff_frequency > 0.0f &&
        sampling_frequency > 0.0f &&
        cutoff_frequency < sampling_frequency / 2.0f &&
        quality_factor > 0.0f;

    if (parameter_valid)
    {
        const float angular_frequency =
            2.0f * PI * cutoff_frequency / sampling_frequency;
        const float cosine = cosf(angular_frequency);
        const float alpha =
            sinf(angular_frequency) / (2.0f * quality_factor);
        const float inverse_a_0 = 1.0f / (1.0f + alpha);
        const float half_sin = sinf(0.5f * angular_frequency);
        const float numerator = 2.0f * half_sin * half_sin;

        B_0 = 0.5f * numerator * inverse_a_0;
        B_1 = numerator * inverse_a_0;
        B_2 = B_0;
        A_1 = -2.0f * cosine * inverse_a_0;
        A_2 = (1.0f - alpha) * inverse_a_0;
    }

    Now = 0.0f;
    Input_1 = 0.0f;
    Input_2 = 0.0f;
    Output_1 = 0.0f;
    Output_2 = 0.0f;
    Out = 0.0f;
    Initialized_Flag = false;
}

/**
 * @brief 执行一次二阶IIR低通滤波
 *
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 */
void Class_Filter_IIR_Second_Order_Low_Pass::TIM_Calculate_PeriodElapsedCallback()
{
    if (!Initialized_Flag)
    {
        return;
    }

    const float output = B_0 * Now + B_1 * Input_1 + B_2 * Input_2 -
                         A_1 * Output_1 - A_2 * Output_2;

    if (Basic_Math_Is_Invalid_Float(output))
    {
        Reset(Now);
        return;
    }

    Input_2 = Input_1;
    Input_1 = Now;
    Output_2 = Output_1;
    Output_1 = output;
    Out = output;
}
