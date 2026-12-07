/**
 * @file alg_filter_iir.h
 * @author zzm
 * @brief IIR滤波器
 * @version 1.1
 * @date 2026-07-31
 */

#ifndef ALG_FILTER_IIR_H
#define ALG_FILTER_IIR_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, 一阶IIR低通滤波器
 *
 * 使用匹配极点法计算系数:
 * y[k] = y[k-1] + alpha * (x[k] - y[k-1])
 * alpha = 1 - exp(-2 * PI * cutoff / sampling)
 *
 * 首个有效样本对齐输出。频率参数有效时令 \f$ f=\min(f_c,f_s/2) \f$，无效时取 \f$ \alpha=1 \f$。
 * \f[
 * \begin{aligned}
 * \alpha&=1-e^{-2\pi f/f_s} \\
 * y_k&=y_{k-1}+\alpha(x_k-y_{k-1})
 * \end{aligned}
 * \f]
 */
class Class_Filter_IIR_First_Order
{
  public:
    void Init(float cutoff_frequency,
              float sampling_frequency);

    inline float Get_Out() const;

    inline float Get_Alpha() const;

    inline bool Get_Initialized_Flag() const;

    inline void Set_Now(float now);

    inline void Reset(float value);

    void TIM_Calculate_PeriodElapsedCallback();

  protected:
    /* 初始化相关常量 --------------------------------------------------------*/

    float Alpha = 1.0f;

    /* 内部变量 --------------------------------------------------------------*/

    float Now = 0.0f;
    float Out = 0.0f;
    bool Initialized_Flag = false;
};

/**
 * @brief Reusable, 二阶IIR陷波滤波器
 *
 * 使用归一化biquad直接I型结构:
 * y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2]
 *        - a1*y[k-1] - a2*y[k-2]
 *
 * 令 \f$ \omega=2\pi f_0/f_s,\ a=\sin(\omega)/(2Q),\ g=1/(1+a) \f$。配置无效时使用直通系数。
 * \f[
 * \begin{aligned}
 * b_0&=b_2=g,\qquad b_1=a_1=-2g\cos\omega,\qquad a_2=(1-a)g \\
 * y_k&=b_0x_k+b_1x_{k-1}+b_2x_{k-2}-a_1y_{k-1}-a_2y_{k-2}
 * \end{aligned}
 * \f]
 */
class Class_Filter_IIR_Second_Order_Notch
{
  public:
    void Init(float center_frequency,
              float sampling_frequency,
              float quality_factor);

    inline float Get_Out() const;

    inline bool Get_Initialized_Flag() const;

    inline void Set_Now(float now);

    inline void Reset(float value);

    void TIM_Calculate_PeriodElapsedCallback();

  protected:
    /* 初始化相关常量 --------------------------------------------------------*/

    float B_0 = 1.0f;
    float B_1 = 0.0f;
    float B_2 = 0.0f;
    float A_1 = 0.0f;
    float A_2 = 0.0f;

    /* 内部变量 --------------------------------------------------------------*/

    float Now = 0.0f;
    float Input_1 = 0.0f;
    float Input_2 = 0.0f;
    float Output_1 = 0.0f;
    float Output_2 = 0.0f;
    float Out = 0.0f;
    bool Initialized_Flag = false;
};

/**
 * @brief Reusable, 二阶IIR低通滤波器
 *
 * 令 \f$ \omega=2\pi f_c/f_s,\ a=\sin(\omega)/(2Q),\ g=1/(1+a) \f$。配置无效时使用直通系数。
 * \f[
 * \begin{aligned}
 * b_0&=b_2=g\sin^2(\omega/2),\qquad b_1=2b_0 \\
 * a_1&=-2g\cos\omega,\qquad a_2=(1-a)g \\
 * y_k&=b_0x_k+b_1x_{k-1}+b_2x_{k-2}-a_1y_{k-1}-a_2y_{k-2}
 * \end{aligned}
 * \f]
 */
class Class_Filter_IIR_Second_Order_Low_Pass
{
  public:
    void Init(float cutoff_frequency,
              float sampling_frequency,
              float quality_factor);

    inline float Get_Out() const;

    inline bool Get_Initialized_Flag() const;

    inline void Set_Now(float now);

    inline void Reset(float value);

    void TIM_Calculate_PeriodElapsedCallback();

  protected:
    float B_0 = 1.0f;
    float B_1 = 0.0f;
    float B_2 = 0.0f;
    float A_1 = 0.0f;
    float A_2 = 0.0f;

    float Now = 0.0f;
    float Input_1 = 0.0f;
    float Input_2 = 0.0f;
    float Output_1 = 0.0f;
    float Output_2 = 0.0f;
    float Out = 0.0f;
    bool Initialized_Flag = false;
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

inline float Class_Filter_IIR_First_Order::Get_Out() const
{
    return Out;
}

inline float Class_Filter_IIR_First_Order::Get_Alpha() const
{
    return Alpha;
}

inline bool Class_Filter_IIR_First_Order::Get_Initialized_Flag() const
{
    return Initialized_Flag;
}

inline void Class_Filter_IIR_First_Order::Set_Now(float now)
{
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }
    Now = now;

    // 首帧直接对齐输入, 避免滤波输出从0缓慢爬升造成启动冲击。
    if (!Initialized_Flag)
    {
        Out = Now;
        Initialized_Flag = true;
    }
}

inline void Class_Filter_IIR_First_Order::Reset(float value)
{
    Now = value;
    Out = value;
    Initialized_Flag = true;
}

inline float Class_Filter_IIR_Second_Order_Notch::Get_Out() const
{
    return Out;
}

inline bool Class_Filter_IIR_Second_Order_Notch::Get_Initialized_Flag() const
{
    return Initialized_Flag;
}

inline void Class_Filter_IIR_Second_Order_Notch::Set_Now(float now)
{
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }

    Now = now;
    if (!Initialized_Flag)
    {
        Reset(Now);
    }
}

inline void Class_Filter_IIR_Second_Order_Notch::Reset(float value)
{
    Now = value;
    Input_1 = value;
    Input_2 = value;
    Output_1 = value;
    Output_2 = value;
    Out = value;
    Initialized_Flag = true;
}

inline float Class_Filter_IIR_Second_Order_Low_Pass::Get_Out() const
{
    return Out;
}

inline bool Class_Filter_IIR_Second_Order_Low_Pass::Get_Initialized_Flag() const
{
    return Initialized_Flag;
}

inline void Class_Filter_IIR_Second_Order_Low_Pass::Set_Now(float now)
{
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }

    Now = now;
    if (!Initialized_Flag)
    {
        Reset(Now);
    }
}

inline void Class_Filter_IIR_Second_Order_Low_Pass::Reset(float value)
{
    Now = value;
    Input_1 = value;
    Input_2 = value;
    Output_1 = value;
    Output_2 = value;
    Out = value;
    Initialized_Flag = true;
}

#endif
