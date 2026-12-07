/**
 * @file alg_dob.h
 * @author zzm
 * @brief 一阶名义模型的Q滤波扰动观测器
 */

#ifndef ALG_DOB_H
#define ALG_DOB_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, 一阶名义模型DOB
 * @details 模型为 Time_Constant * dy/dt + y = Gain * (u + d)。
 * 使用零阶保持离散模型和两个相同实极点的Q滤波器。
 * y为测量输出, u为实际控制输入, d为输入端等效扰动。
 * 输出为上一采样区间等效扰动的滤波估计, 与u同单位, 可包含模型误差。
 * Init成功后使用, 调用方保证固定采样周期, y[k]与上一周期实际输入u[k-1]对齐。
 */
class Class_DOB_First_Order
{
  public:
    bool Init(float gain, float time_constant, float filter_frequency, float d_t = 0.001f);

    void Reset(float now = 0.0f);

    inline float Get_Out() const;

    inline void Set_Now(float now);

    inline void Set_Input(float input);

    /**
     * 令 \f$ T=\mathrm{d\_t},\ g=\mathrm{gain},\ \tau=\mathrm{time\_constant} \f$，f 为 filter_frequency，F 为 Filter_Out，u 为本次计算使用的 Input。
     * \f[
     * \begin{aligned}
     * \alpha&=1-e^{-2\pi fT},\qquad D=\alpha/[g(1-e^{-T/\tau})] \\
     * F_k&=F_{k-1}+D(y_k-y_{k-1})+\alpha(y_{k-1}/g-u-F_{k-1}) \\
     * O_k&=O_{k-1}+\alpha(F_k-O_{k-1})
     * \end{aligned}
     * \f]
     */
    void TIM_Calculate_PeriodElapsedCallback();

  protected:
    float Gain_Inverse = 0.0f;    ///< 名义模型静态增益的倒数
    float Filter_Alpha = 0.0f;    ///< Q滤波器每个一阶节的更新系数
    float Difference_Gain = 0.0f; ///< 逆模型差分项与第一级低通合并后的增益

    float Now = 0.0f;        ///< 当前测量y[k]
    float Input = 0.0f;      ///< 上一采样区间实际施加的u[k-1]
    float Pre_Now = 0.0f;    ///< 上次计算使用的测量y[k-1]
    float Filter_Out = 0.0f; ///< 第一级Q滤波输出
    float Out = 0.0f;        ///< 第二级Q滤波输出, 即扰动估计
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取最近一次计算的等效扰动估计
 * @return 与模型输入同单位的扰动估计值
 */
inline float Class_DOB_First_Order::Get_Out() const
{
    return (Out);
}

/**
 * @brief 设置本次观测使用的测量值
 * @param now 当前采样时刻的测量y[k]
 */
inline void Class_DOB_First_Order::Set_Now(float now)
{
    Now = now;
}

/**
 * @brief 设置产生当前测量的上一周期输入
 * @param input 上一采样周期限幅后实际施加的输入, 与名义模型输入同单位
 */
inline void Class_DOB_First_Order::Set_Input(float input)
{
    Input = input;
}

#endif
