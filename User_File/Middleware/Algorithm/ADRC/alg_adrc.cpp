/**
 * @file    alg_adrc.cpp
 * @author  zzm
 * @brief   二阶线性自抗扰控制与跟踪微分器实现
 */

#include "alg_adrc.h"

#include "alg_basic.h"

bool Class_LESO_Second_Order::Init(float b0, float omega_o, float d_t)
{
    return ESO.Init(b0, omega_o, d_t);
}

bool Class_LESO_Second_Order::Reset(float position, float velocity)
{
    return ESO.Try_Reset(position, velocity);
}

bool Class_LESO_Second_Order::Update(float measurement, float applied_input)
{
    return ESO.Update(measurement, applied_input);
}

/**
 * 令 \f$ T=\mathrm{d\_t},\ s=\omega T,\ a=e^{-s} \f$。位置增益 g 在小步长分支使用四次多项式。
 * \f[
 * g=\begin{cases}
 * s^2[1/2-s(1/3-s/8)],&s<0.01\\
 * -\operatorname{expm1}(-s)-sa,&s\ge0.01
 * \end{cases}
 * \f]
 * 从速度到位置的系数为 \f$ Ta \f$，速度校正增益为 \f$ \omega sa \f$，旧速度保留系数为 \f$ a-sa \f$。
 */
bool Class_TD::Init(float omega, float d_t)
{
    if (!isfinite(omega) || omega <= 0.0f || !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega * d_t;
    if (!isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    const float pole = expf(-bandwidth_step);
    const float scaled_pole = bandwidth_step * pole;
    // 小步长下以级数计算 1 - (1 + omega*d_t)*pole，避免相近数相减。
    const float position_gain = bandwidth_step < 0.01f
                                    ? bandwidth_step * bandwidth_step *
                                          (0.5f - bandwidth_step * (1.0f / 3.0f - bandwidth_step * 0.125f))
                                    : -expm1f(-bandwidth_step) - scaled_pole;
    const float velocity_gain = omega * scaled_pole;
    if (position_gain <= 0.0f || !isfinite(velocity_gain))
    {
        return false;
    }
    Position_Gain = position_gain;
    Position_From_Velocity = d_t * pole;
    Velocity_Gain = velocity_gain;
    Velocity_Retention = pole - scaled_pole;
    return Reset();
}

bool Class_TD::Reset(float position)
{
    if (!isfinite(position))
    {
        return false;
    }
    Position = position;
    Velocity = 0.0f;
    return true;
}

/**
 * 以本拍目标 r 减旧位置 p 计算误差；两个候选状态均使用旧速度 v。g、s、a 为 Init 配置的增益、带宽步长和极点。
 * \f[
 * \begin{aligned}
 * e&=r-p,\qquad p^+=p+(ge+Tav) \\
 * v^+&=(a-sa)v+\omega sa e
 * \end{aligned}
 * \f]
 */
bool Class_TD::Update(float target)
{
    const float error = target - Position;
    const float position = Position + (Position_Gain * error + Position_From_Velocity * Velocity);
    const float velocity = Velocity_Retention * Velocity + Velocity_Gain * error;
    if (!isfinite(position) || !isfinite(velocity))
    {
        return false;
    }
    Position = position;
    Velocity = velocity;
    return true;
}

/**
 * 由闭环带宽和周期计算位置与速度反馈增益，二者均已包含输入增益的倒数。
 * \f[
 * \begin{aligned}
 * T&=\mathrm{d\_t},\qquad d=-\operatorname{expm1}(-\omega_c T),\qquad h=d/T \\
 * K_p&=(h/b_0)h,\qquad K_v=(h/b_0)(2-d/2)
 * \end{aligned}
 * \f]
 */
bool Class_LADRC_Second_Order::Init(float b0, float omega_o, float omega_c, float out_max, float d_t)
{
    if (!isfinite(b0) || b0 == 0.0f || !isfinite(omega_c) || omega_c <= 0.0f ||
        !isfinite(out_max) || out_max <= 0.0f || !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega_c * d_t;
    const float pole_distance = -expm1f(-bandwidth_step);
    const float rate = pole_distance / d_t;
    // 为零阶保持双积分模型配置重复离散极点，同时折入 1/b0。
    const float k_position = (rate / b0) * rate;
    const float k_velocity = (rate / b0) * (2.0f - 0.5f * pole_distance);
    if (!isfinite(bandwidth_step) || !isfinite(k_position) || k_position == 0.0f ||
        !isfinite(k_velocity) || k_velocity == 0.0f || !Observer.Init(b0, omega_o, d_t))
    {
        return false;
    }

    K_Position = k_position;
    K_Velocity = k_velocity;
    Out_Max = out_max;
    Ref_Position = 0.0f;
    Ref_Velocity = 0.0f;
    Out = 0.0f;
    return true;
}

bool Class_LADRC_Second_Order::Reset(float position, float velocity)
{
    if (!Observer.Reset(position, velocity))
    {
        return false;
    }
    Set_Ref(position, 0.0f);
    Out = 0.0f;
    return true;
}

void Class_LADRC_Second_Order::Set_Ref(float position, float velocity)
{
    Ref_Position = position;
    Ref_Velocity = velocity;
}

bool Class_LADRC_Second_Order::TIM_Calculate_PeriodElapsedCallback(float measurement)
{
    return TIM_Calculate_PeriodElapsedCallback(measurement, Out);
}

/**
 * 用上一拍实际输入和本拍测量更新 ESO 后，按新观测量计算并限幅；单参数重载将上一拍 Out 作为实际输入。
 * \f[
 * \begin{aligned}
 * u_*&=K_p(r_p-Z_1)+K_v(r_v-Z_2)-Z_3/b_0 \\
 * u&=\min(U,\max(-U,u_*)),\qquad U=\mathrm{Out\_Max}
 * \end{aligned}
 * \f]
 * 观测更新失败或指令非有限时，本拍输出为零。
 */
bool Class_LADRC_Second_Order::TIM_Calculate_PeriodElapsedCallback(float measurement, float applied_input)
{
    if (!Observer.Update(measurement, applied_input))
    {
        Out = 0.0f;
        return false;
    }
    const float command = K_Position * (Ref_Position - Observer.Get_Z1()) +
                          K_Velocity * (Ref_Velocity - Observer.Get_Z2()) - Observer.Get_Compensation();
    if (!isfinite(command))
    {
        Out = 0.0f;
        return false;
    }
    Out = Basic_Math_Constrain(command, -Out_Max, Out_Max);
    return true;
}

bool Class_Actuator_Lag_Model::Init(float time_constant, float d_t, uint16_t delay_steps)
{
    if (!isfinite(time_constant) || time_constant < 0.0f || !isfinite(d_t) || d_t <= 0.0f ||
        delay_steps > MAX_DELAY_STEPS)
    {
        return false;
    }

    float lag_gain = 1.0f;
    if (time_constant > 0.0f)
    {
        const float ratio = d_t / time_constant;
        if (!isfinite(ratio) || ratio <= 0.0f)
        {
            return false;
        }
        lag_gain = -expm1f(-ratio);
        if (!isfinite(lag_gain) || lag_gain <= 0.0f || lag_gain > 1.0f)
        {
            return false;
        }
    }

    Lag_Gain = lag_gain;
    Delay_Steps = delay_steps;
    Initialized = true;
    return Reset(0.0f);
}

bool Class_Actuator_Lag_Model::Reset(float initial_input)
{
    if (!Initialized || !isfinite(initial_input))
    {
        return false;
    }
    State = initial_input;
    Output = initial_input;
    Buffer_Index = 0U;
    for (uint16_t i = 0U; i < MAX_DELAY_STEPS; ++i)
    {
        Delay_Buffer[i] = initial_input;
    }
    return true;
}

bool Class_Actuator_Lag_Model::Update(float applied_command)
{
    if (!Initialized || !isfinite(applied_command))
    {
        return false;
    }
    const float next_state = State + Lag_Gain * (applied_command - State);
    if (!isfinite(next_state))
    {
        return false;
    }

    State = next_state;
    if (Delay_Steps == 0U)
    {
        Output = next_state;
        return true;
    }

    const float delayed = Delay_Buffer[Buffer_Index];
    Delay_Buffer[Buffer_Index] = next_state;
    Buffer_Index = static_cast<uint16_t>((Buffer_Index + 1U) == Delay_Steps ? 0U : (Buffer_Index + 1U));
    Output = delayed;
    return true;
}
