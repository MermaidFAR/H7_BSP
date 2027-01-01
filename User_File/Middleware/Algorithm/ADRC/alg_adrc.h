/**
 * @file alg_adrc.h
 * @author zzm
 * @brief 二阶 LADRC、线性跟踪微分器和旧 LESO 接口。
 */

#ifndef ALG_ADRC_H
#define ALG_ADRC_H

#include "alg_eso.h"
#include <stdint.h>

/** @brief 保留原 LESO 接口，观测状态和计算全部由 Class_ESO_Second_Order 持有。 */
class Class_LESO_Second_Order
{
  public:
    bool Init(float b0, float omega_o, float d_t);
    bool Reset(float position = 0.0f, float velocity = 0.0f);
    /**
     * 二阶 ESO 更新成功后，\f$ (Z_1,Z_2,Z_3)=(\hat p,\hat v,\hat d),\quad c=Z_3/b_0 \f$。
     */
    bool Update(float measurement, float applied_input);

    float Get_Z1() const
    {
        return ESO.Get_Position();
    }
    float Get_Z2() const
    {
        return ESO.Get_Velocity();
    }
    float Get_Z3() const
    {
        return ESO.Get_Disturbance();
    }
    float Get_Compensation() const
    {
        return ESO.Get_Compensation();
    }

  private:
    Class_ESO_Second_Order ESO;
};

/**
 * @brief 临界阻尼线性跟踪微分器，按零阶保持精确离散。
 * @details omega 单位 rad/s，d_t 单位 s。位置与 target 同单位，速度为该单位每秒。
 * 降低 omega 可平滑目标和目标速度，代价是更大的跟踪滞后。Init 后使用 Reset
 * 对齐初始目标。Update 失败时保留上一组有效输出。
 * @code
 * Class_TD td;
 * if (td.Init(20.0f, 0.001f) && td.Reset(0.0f) && td.Update(0.5f))
 * {
 *     const float position_ref = td.Get_Position();
 *     const float velocity_ref = td.Get_Velocity();
 *     (void)position_ref;
 *     (void)velocity_ref;
 * }
 * @endcode
 */
class Class_TD
{
  public:
    bool Init(float omega, float d_t);
    bool Reset(float position = 0.0f);
    /**
     * 令 \f$ T=\mathrm{d\_t},\ s=\omega T,\ a=e^{-s},\ e=r-p \f$。位置增益采用 Init 的小步长分支。
     * \f[
     * g=\begin{cases}
     * s^2(1/2-s(1/3-s/8)),&s<0.01\\
     * 1-a-sa,&s\ge0.01
     * \end{cases}
     * \f]
     * 下一拍的位置与速度均从同一拍的状态计算。
     * \f[
     * \begin{aligned}
     * p^+&=p+g e+Ta v \\
     * v^+&=(a-sa)v+\omega sa e
     * \end{aligned}
     * \f]
     */
    bool Update(float target);

    float Get_Position() const
    {
        return Position;
    }
    float Get_Velocity() const
    {
        return Velocity;
    }

  private:
    float Position_Gain = 0.0f;
    float Position_From_Velocity = 0.0f;
    float Velocity_Gain = 0.0f;
    float Velocity_Retention = 0.0f;
    float Position = 0.0f;
    float Velocity = 0.0f;
};

/**
 * @brief LESO 和带宽参数化反馈组成的二阶 LADRC。
 * @details b0 单位同 LESO，omega_o、omega_c 为 rad/s，d_t 为 s，out_max 与 u 同单位。
 * 辨识 b0，先以较低 omega_c 闭环试调，再以约 3 倍 omega_c 为 omega_o 起点，
 * 根据噪声、滞后和饱和情况调整。离散反馈在理想双积分模型上的两个闭环极点为
 * exp(-omega_c * d_t)。Set_Ref 可传入 TD/轨迹模块给出的同单位位置和速度。
 * Init 成功后使用。Init 和 Reset 后 Get_Out() 为零。单参数版本用上一周期本类输出进行观测，
 * 当输出经外部限幅或覆盖时，使用双参数版本传入上一周期实际施加的控制量。
 * 数值异常时返回 false 且清零本周期输出。单一调用上下文使用。
 * @see https://engagedscholarship.csuohio.edu/enece_facpub/528/
 * @see https://doi.org/10.1007/978-3-031-72687-3
 * @code
 * Class_LADRC_Second_Order ladrc;
 * Class_TD td;
 * if (ladrc.Init(2.0f, 60.0f, 20.0f, 3.0f, 0.001f) &&
 *     ladrc.Reset(0.1f) && td.Init(15.0f, 0.001f) && td.Reset(0.1f))
 * {
 *     // 每 1 ms 执行一次。这里以首个采样为例。
 *     if (td.Update(0.2f))
 *     {
 *         ladrc.Set_Ref(td.Get_Position(), td.Get_Velocity());
 *         const bool valid = ladrc.TIM_Calculate_PeriodElapsedCallback(0.1f);
 *         const float command = ladrc.Get_Out();
 *         (void)valid;
 *         (void)command;
 *     }
 * }
 * @endcode
 */
class Class_LADRC_Second_Order
{
  public:
    bool Init(float b0, float omega_o, float omega_c, float out_max, float d_t);
    bool Reset(float position = 0.0f, float velocity = 0.0f);
    void Set_Ref(float position, float velocity = 0.0f);

    bool TIM_Calculate_PeriodElapsedCallback(float measurement);
    /**
     * 令 \f$ T=\mathrm{d\_t},\ d=1-e^{-\omega_c T},\ h=d/T \f$。使用刚更新的观测量，失败时输出零。
     * \f[
     * \begin{aligned}
     * K_p&=h^2/b_0,\qquad K_v=h(2-d/2)/b_0 \\
     * u_*&=K_p(r_p-Z_1)+K_v(r_v-Z_2)-Z_3/b_0 \\
     * u&=\min(U,\max(-U,u_*)),\qquad U=\mathrm{Out\_Max}
     * \end{aligned}
     * \f]
     */
    bool TIM_Calculate_PeriodElapsedCallback(float measurement, float applied_input);

    float Get_Out() const
    {
        return Out;
    }
    const Class_LESO_Second_Order &Get_Observer() const
    {
        return Observer;
    }

  private:
    Class_LESO_Second_Order Observer;
    float K_Position = 0.0f;
    float K_Velocity = 0.0f;
    float Out_Max = 0.0f;
    float Ref_Position = 0.0f;
    float Ref_Velocity = 0.0f;
    float Out = 0.0f;
};

/**
 * @brief 执行器一阶惯性滞后与纯延迟对齐模型，用于为 ESO/LADRC 提供与测量同步的等效输入。
 * @details 解决真实电机响应滞后与传感/通信延迟导致观测器将确定性滞后误判为外扰的问题。
 * time_constant 为执行器一阶时间常数（单位 s，0 表示无一阶滞后），d_t 为控制周期（s），
 * delay_steps 为等效纯延迟拍数（0 至 MAX_DELAY_STEPS）。
 * Init 成功后以当前稳态输入 Reset；每周期先取 Get_Output() 喂给 ESO/LADRC 的双参数
 * Update / TIM_Calculate_PeriodElapsedCallback，再把本拍实际下发的限幅指令传入 Update()。
 * 非法配置或非有限输入均返回 false 并保留上次有效状态。零堆分配，单一调用上下文使用。
 * @code
 * Class_LADRC_Second_Order ladrc;
 * Class_Actuator_Lag_Model actuator;
 * if (ladrc.Init(2.0f, 60.0f, 15.0f, 5.0f, 0.001f) && ladrc.Reset(0.0f) &&
 *     actuator.Init(0.03f, 0.001f, 5U) && actuator.Reset(0.0f))
 * {
 *     // 每 1 ms 先用延迟对齐后的等效执行量更新 LADRC，再推进执行器模型。
 *     if (ladrc.TIM_Calculate_PeriodElapsedCallback(measured, actuator.Get_Output()))
 *     {
 *         const float cmd = ladrc.Get_Out();
 *         actuator.Update(cmd);
 *     }
 * }
 * @endcode
 */
class Class_Actuator_Lag_Model
{
  public:
    static constexpr uint16_t MAX_DELAY_STEPS = 32U;

    /**
     * 令 \f$ T=\mathrm{d\_t},\ \tau=\mathrm{time\_constant} \f$。
     * 当 \f$ \tau=0 \f$ 时 \f$ \beta=1 \f$；当 \f$ \tau>0 \f$ 时 \f$ \beta=-\operatorname{expm1}(-T/\tau) \f$。
     */
    bool Init(float time_constant, float d_t, uint16_t delay_steps = 0U);
    bool Reset(float initial_input = 0.0f);
    /**
     * 按零阶保持推进一阶执行器状态并同步维护定长环形延迟队列：
     * \f[
     * m^+ = m + \beta (u_{\mathrm{cmd}} - m)
     * \f]
     * 当 delay_steps 为 0 时 Get_Output() 等于 \f$ m^+ \f$；否则输出队列中最老的 \f$ m_{k-\mathrm{delay}} \f$。
     */
    bool Update(float applied_command);

    bool Is_Initialized() const
    {
        return Initialized;
    }
    float Get_Output() const
    {
        return Output;
    }
    float Get_Actuator_State() const
    {
        return State;
    }
    uint16_t Get_Delay_Steps() const
    {
        return Delay_Steps;
    }

  private:
    bool Initialized = false;
    float Lag_Gain = 1.0f;
    float State = 0.0f;
    float Output = 0.0f;
    uint16_t Delay_Steps = 0U;
    uint16_t Buffer_Index = 0U;
    float Delay_Buffer[MAX_DELAY_STEPS] = {};
};

#endif
