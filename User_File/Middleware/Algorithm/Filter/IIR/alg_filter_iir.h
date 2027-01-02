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
 * @brief 二阶滤波器共用的直接 I 型 Biquad。各实例独立保存系数及输入、输出历史。
 *
 * 运行时只计算下式，滤波类型仅在初始化时决定分子系数。
 * \f[
 * y_k=b_0x_k+b_1x_{k-1}+b_2x_{k-2}-a_1y_{k-1}-a_2y_{k-2}
 * \f]
 */
class Class_Filter_IIR_Biquad
{
  protected:
    enum Response : int
    {
        IIR_RESPONSE_NOTCH,
        IIR_RESPONSE_LOW_PASS
    };

    void Configure(Response response, float frequency, float sampling_frequency, float quality_factor);
    void Calculate();
    inline void Set_Input(float now);
    inline void Reset_State(float value);

    // 默认直通。分母首项 a0 已归一化为 1。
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

/** @brief 二阶陷波。中心频率与采样频率均以 Hz 计，Q 越高阻带越窄。 */
class Class_Filter_IIR_Second_Order_Notch : protected Class_Filter_IIR_Biquad
{
  public:
    void Init(float center_frequency, float sampling_frequency, float quality_factor);
    float Get_Out() const { return Out; }
    bool Get_Initialized_Flag() const { return Initialized_Flag; }
    void Set_Now(float now) { Set_Input(now); }
    void Reset(float value) { Reset_State(value); }
    void TIM_Calculate_PeriodElapsedCallback();
};

/** @brief 二阶低通。截止频率与采样频率均以 Hz 计，Q 决定截止附近的响应。 */
class Class_Filter_IIR_Second_Order_Low_Pass : protected Class_Filter_IIR_Biquad
{
  public:
    void Init(float cutoff_frequency, float sampling_frequency, float quality_factor);
    float Get_Out() const { return Out; }
    bool Get_Initialized_Flag() const { return Initialized_Flag; }
    void Set_Now(float now) { Set_Input(now); }
    void Reset(float value) { Reset_State(value); }
    void TIM_Calculate_PeriodElapsedCallback();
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

inline void Class_Filter_IIR_Biquad::Set_Input(float now)
{
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }
    // 首个有效输入预填全部历史，避免从零启动的阶跃。
    if (!Initialized_Flag)
    {
        Reset_State(now);
        return;
    }
    Now = now;
}

inline void Class_Filter_IIR_Biquad::Reset_State(float value)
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
