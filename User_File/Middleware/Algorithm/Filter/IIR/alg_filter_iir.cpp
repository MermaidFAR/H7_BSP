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
 * @brief 两种响应共用分母，初始化时选择分子。频率单位为 Hz。
 *
 * 令 \f$\omega=2\pi f/f_s,\ \alpha=\sin(\omega)/(2Q),\ g=1/(1+\alpha)\f$。
 * \f[
 *  a_1=-2g\cos\omega,\quad a_2=(1-\alpha)g,\quad
 *  (b_0,b_1,b_2)=
 *  \begin{cases}
 *    (g,a_1,g) & \text{notch} \\
 *    g\sin^2(\omega/2)(1,2,1) & \text{low-pass}
 *  \end{cases}
 * \f]
 */
void Class_Filter_IIR_Biquad::Configure(Response response, float frequency, float sampling_frequency,
                                        float quality_factor)
{
    // 每次重配都从直通系数和空历史开始，包括无效配置。
    *this = Class_Filter_IIR_Biquad{};
    if (Basic_Math_Is_Invalid_Float(frequency) || Basic_Math_Is_Invalid_Float(sampling_frequency) ||
        Basic_Math_Is_Invalid_Float(quality_factor) || frequency <= 0.0f || sampling_frequency <= 0.0f ||
        frequency >= sampling_frequency / 2.0f || quality_factor <= 0.0f)
    {
        return;
    }

    const float angular_frequency = 2.0f * PI * frequency / sampling_frequency;
    const float cosine = cosf(angular_frequency);
    const float alpha = sinf(angular_frequency) / (2.0f * quality_factor);
    const float inverse_a_0 = 1.0f / (1.0f + alpha);
    A_1 = -2.0f * cosine * inverse_a_0;
    A_2 = (1.0f - alpha) * inverse_a_0;

    if (response == IIR_RESPONSE_NOTCH)
    {
        B_0 = inverse_a_0;
        B_1 = A_1;
    }
    else
    {
        // 半角恒等式避免低截止频率下 1 - cos(ω) 的相消。
        const float half_sin = sinf(0.5f * angular_frequency);
        const float numerator = 2.0f * half_sin * half_sin;
        B_0 = 0.5f * numerator * inverse_a_0;
        B_1 = numerator * inverse_a_0;
    }
    B_2 = B_0;
}

void Class_Filter_IIR_Biquad::Calculate()
{
    if (!Initialized_Flag)
    {
        return;
    }
    const float output = B_0 * Now + B_1 * Input_1 + B_2 * Input_2 -
                         A_1 * Output_1 - A_2 * Output_2;
    if (Basic_Math_Is_Invalid_Float(output))
    {
        // 保留当前输入，避免异常结果进入后续递推。
        Reset_State(Now);
        return;
    }
    Input_2 = Input_1;
    Input_1 = Now;
    Output_2 = Output_1;
    Output_1 = output;
    Out = output;
}

void Class_Filter_IIR_Second_Order_Notch::Init(float center_frequency, float sampling_frequency,
                                               float quality_factor)
{
    Configure(IIR_RESPONSE_NOTCH, center_frequency, sampling_frequency, quality_factor);
}

void Class_Filter_IIR_Second_Order_Notch::TIM_Calculate_PeriodElapsedCallback()
{
    Calculate();
}

void Class_Filter_IIR_Second_Order_Low_Pass::Init(float cutoff_frequency, float sampling_frequency,
                                                  float quality_factor)
{
    Configure(IIR_RESPONSE_LOW_PASS, cutoff_frequency, sampling_frequency, quality_factor);
}

void Class_Filter_IIR_Second_Order_Low_Pass::TIM_Calculate_PeriodElapsedCallback()
{
    Calculate();
}
