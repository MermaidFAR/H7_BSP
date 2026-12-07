/**
 * @file alg_dob.cpp
 * @author zzm
 * @brief 一阶名义模型的Q滤波扰动观测器
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_dob.h"

#include <math.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化DOB, 成功后按零初值复位
 * @param gain 名义模型静态增益, 非零
 * @param time_constant 名义模型时间常数, s, 大于0
 * @param filter_frequency Q滤波器的双重极点频率, Hz, 大于0且小于采样频率的一半
 * @param d_t 固定采样周期, s, 大于0
 * @return 参数及系数有效时返回true, 否则保留原配置和状态并返回false
 * @note 极点频率不是整个Q的-3dB截止频率; 非零初始测量需另行Reset对齐。
 *
 * T 为 d_t，g 为 gain，τ 为 time_constant，f 为 filter_frequency。模型步长及低通系数都使用 expm1 求值。
 * \f[
 * \begin{aligned}
 * m&=-\operatorname{expm1}(-T/\tau),\qquad \alpha=-\operatorname{expm1}(-2\pi fT) \\
 * D&=\alpha/(g m),\qquad \mathrm{Gain\_Inverse}=1/g
 * \end{aligned}
 * \f]
 */
bool Class_DOB_First_Order::Init(float gain, float time_constant, float filter_frequency, float d_t)
{
    if (Basic_Math_Is_Invalid_Float(gain) ||
        Basic_Math_Is_Invalid_Float(time_constant) ||
        Basic_Math_Is_Invalid_Float(filter_frequency) ||
        Basic_Math_Is_Invalid_Float(d_t) ||
        gain == 0.0f || time_constant <= 0.0f ||
        filter_frequency <= 0.0f || d_t <= 0.0f ||
        filter_frequency * d_t >= 0.5f)
    {
        return (false);
    }

    // beta = 1-exp(-Ts/tau), 名义离散模型为y[k]=(1-beta)*y[k-1]+Gain*beta*(u+d)[k-1]
    // expm1f避免指数接近1时, 直接相减损失精度
    float model_step = -expm1f(-d_t / time_constant);
    float gain_inverse = 1.0f / gain;
    float filter_alpha = -expm1f(-2.0f * PI * filter_frequency * d_t);
    // 将逆模型的1/(Gain*beta)与第一级Q的alpha合并
    float difference_gain = filter_alpha / (gain * model_step);
    if (Basic_Math_Is_Invalid_Float(gain_inverse) ||
        Basic_Math_Is_Invalid_Float(difference_gain) || filter_alpha <= 0.0f)
    {
        return (false);
    }

    Gain_Inverse = gain_inverse;
    Filter_Alpha = filter_alpha;
    Difference_Gain = difference_gain;

    Reset();
    return (true);
}

/**
 * @brief 以当前测量值为起点清空观测状态
 * @param now 复位时刻的测量y[0], 与后续Set_Now同单位
 * @details 下一次计算应传入一个采样周期后的测量值及该周期实际施加的输入。
 * 保留模型和滤波系数, 将扰动估计及两级滤波状态清零。
 */
void Class_DOB_First_Order::Reset(float now)
{
    Now = now;
    Pre_Now = now;
    Input = 0.0f;
    Filter_Out = 0.0f;
    Out = 0.0f;
}

/**
 * @brief 按配置采样周期执行一次扰动观测
 * @details 逆模型残差为(y[k]-(1-beta)*y[k-1])/(Gain*beta)-u[k-1]。
 * 第一级将残差与低通合并计算, 再串联第二级低通, 不先生成未滤波的差分商。
 * @note 每次调用前更新Now和Input; 一个采样周期计算一次。
 *
 * y 为 Now，u 为 Input，F 为内部 Filter_Out，O 为对外输出。第二级使用本拍刚算出的 F。
 * \f[
 * \begin{aligned}
 * F_k&=F_{k-1}+D(y_k-y_{k-1})+\alpha(y_{k-1}/g-u-F_{k-1}) \\
 * O_k&=O_{k-1}+\alpha(F_k-O_{k-1})
 * \end{aligned}
 * \f]
 */
void Class_DOB_First_Order::TIM_Calculate_PeriodElapsedCallback()
{
    if (Basic_Math_Is_Invalid_Float(Now) || Basic_Math_Is_Invalid_Float(Input))
    {
        return;
    }

    const float next_filter_out = Filter_Out +
                                  Difference_Gain * (Now - Pre_Now) +
                                  Filter_Alpha * (Gain_Inverse * Pre_Now - Input - Filter_Out);
    const float next_out = Out + Filter_Alpha * (next_filter_out - Out);
    if (Basic_Math_Is_Invalid_Float(next_filter_out) || Basic_Math_Is_Invalid_Float(next_out))
    {
        return;
    }

    Filter_Out = next_filter_out;
    Out = next_out;
    Pre_Now = Now;
}
