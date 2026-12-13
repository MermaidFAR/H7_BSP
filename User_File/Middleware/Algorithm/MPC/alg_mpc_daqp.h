/**
 * @file alg_mpc_daqp.h
 * @brief 短时域凝聚线性 MPC，基于定长双精度对偶有效集求解器 Class_QP_DAQP。
 */

#ifndef ALG_MPC_DAQP_H
#define ALG_MPC_DAQP_H

#include "alg_matrix.h"
#include "alg_qp_daqp.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/**
 * @brief Reusable, 短时域凝聚线性 MPC（基于 DAQP 对偶有效集求解器）。
 * @details 求解固定 LTI 离散系统 \f$ x_{k+1}=Ax_k+Bu_k \f$ 的有限时域最优控制问题：
 * \f[
 * \begin{aligned}
 * \min_{u_0,\ldots,u_{N-1}}\quad
 * &\frac{1}{2}\sum_{k=0}^{N-1}\Big(\|x_k-r_k\|_Q^2+\|u_k\|_R^2\Big)+\frac{1}{2}\|x_N-r_N\|_P^2 \\
 * \text{s.t.}\quad &u_{\min}\le u_k\le u_{\max},\qquad x_{\min}\le x_{k+1}\le x_{\max} \\
 * &l_c\le C_x x_k + C_u u_k \le u_c,\qquad l_f\le C_f x_N\le u_f
 * \end{aligned}
 * \f]
 *
 * Init 阶段在双精度下离线凝聚 \f$ H=\bar R+\Gamma^T\bar Q\Gamma \f$ 并完成 Cholesky 分解；
 * 仅缓存 \f$ A^d B\ (d=0,\ldots,N-1) \f$，不常驻完整预测矩阵 \f$ \Gamma \f$。
 * 在线更新当前状态 X_Now、常值参考或逐步参考轨迹、输入盒、状态盒、动态约束上下界，
 * 甚至在线替换阶段/终端约束法向量，均无需重新分解 H；其中梯度更新通过伴随递推在 O(N) 内完成。
 *
 * 槽位分配规则：
 * - 自定义阶段/终端约束由调用方按 slot（0..Max_Inequalities-1）管理，建议从 0 向上编号；
 * - Set_State_Bounds 自动从高槽位（Max_Inequalities-1）向下占用空闲槽，不覆写自定义槽；
 *   同一 mask 重复更新状态上下界时仅 O(N) 改写界值，不破坏活动集热启动。
 *
 * 大规模实例（如 Horizon*Control_Dim >= 16）建议静态存放于 .ram_d1_data，并使用带
 * Struct_Init_Workspace 的 Init 重载控制调用栈峰。失败时 Get_Out() 返回输入盒内最接近零的值，
 * 调用方应检查 TIM_Calculate_PeriodElapsedCallback() 返回值及 Get_QP_Status()。
 * @see https://arxiv.org/abs/2103.16236
 * @see https://arxiv.org/abs/2603.09342
 * @code
 * static Class_MPC_DAQP<2, 1, 5, 16> mpc;
 * const float a[] = {1.0f, 0.05f, 0.0f, 1.0f};
 * const float b[] = {0.00125f, 0.05f};
 * const float q[] = {4.0f, 0.0f, 0.0f, 1.0f};
 * const float r[] = {0.1f};
 * const float u_lo[] = {-2.0f}, u_hi[] = {2.0f};
 * if (mpc.Init(Class_Matrix_f32<2, 2>(a), Class_Matrix_f32<2, 1>(b),
 *              Class_Matrix_f32<2, 2>(q), Class_Matrix_f32<1, 1>(r),
 *              Class_Matrix_f32<2, 2>(q), Class_Matrix_f32<1, 1>(u_lo),
 *              Class_Matrix_f32<1, 1>(u_hi)))
 * {
 *     const float x0[] = {0.5f, 0.0f};
 *     mpc.Set_Now(Class_Matrix_f32<2, 1>(x0));
 *     const bool ok = mpc.TIM_Calculate_PeriodElapsedCallback();
 *     (void)ok;
 * }
 * @endcode
 */
template <int State_Dim, int Control_Dim, int Horizon, int Max_Inequalities>
class Class_MPC_DAQP
{
    static_assert(State_Dim >= 1 && State_Dim <= 6, "DAQP MPC supports 1 to 6 states");
    static_assert(Control_Dim >= 1 && Control_Dim <= 4, "DAQP MPC supports 1 to 4 inputs");
    static_assert(Horizon >= 1 && Horizon <= 8, "DAQP MPC supports 1 to 8 steps");
    static_assert(Horizon * Control_Dim <= 32, "DAQP MPC supports at most 32 decision variables");
    static_assert(Max_Inequalities >= 1 && Max_Inequalities <= 80, "DAQP MPC supports 1 to 80 inequalities");

  private:
    template <bool Enabled, int Tag = 0>
    struct Stack_Init_Guard
    {
    };

    template <int Tag>
    struct Stack_Init_Guard<true, Tag>
    {
        typedef int Type;
    };

  public:
    static constexpr int VAR_DIM = Horizon * Control_Dim;
    static constexpr uint32_t ALL_STATES = ((uint32_t) 1 << State_Dim) - 1;

    using State = Class_Matrix_f32<State_Dim, 1>;
    using Input = Class_Matrix_f32<Control_Dim, 1>;
    using State_Matrix = Class_Matrix_f32<State_Dim, State_Dim>;
    using Input_Model = Class_Matrix_f32<State_Dim, Control_Dim>;
    using Input_Matrix = Class_Matrix_f32<Control_Dim, Control_Dim>;
    using Solver_Type = Class_QP_DAQP<VAR_DIM, Max_Inequalities>;

    /** @brief Init 阶段凝聚 Hessian 与 QP 预分解用的外部工作区，可静态放在 .ram_d1_data 避免大栈帧。 */
    struct Struct_Init_Workspace
    {
      private:
        friend class Class_MPC_DAQP;
        double Hessian[VAR_DIM * VAR_DIM];
        double Power_AB[Horizon][State_Dim][Control_Dim];
        typename Solver_Type::Struct_Init_Workspace QP_Workspace;
    };

    static constexpr size_t MAX_STACK_INIT_WORKSPACE_BYTES = 2048;
    static constexpr bool ALLOW_STACK_INIT = sizeof(Struct_Init_Workspace) <= MAX_STACK_INIT_WORKSPACE_BYTES;

    /** @brief 使用外部工作区初始化凝聚 MPC（重配失败不破坏旧配置）。 @author zzm */
    bool Init(const State_Matrix &a, const Input_Model &b, const State_Matrix &q,
              const Input_Matrix &r, const State_Matrix &terminal_weight,
              const Input &u_min, const Input &u_max, Struct_Init_Workspace &workspace,
              uint32_t max_iterations = 64, double primal_tolerance = 1.0e-7,
              double dual_tolerance = 1.0e-9, bool warm_start = true)
    {
        if (!a.Is_Finite() || !b.Is_Finite() || !Valid_Box(u_min, u_max) ||
            !Valid_Weight(q, true) || !Valid_Weight(terminal_weight, true) || !Valid_Weight(r, false))
        {
            return false;
        }

        if (!Build_Condensed_Hessian(a, b, q, r, terminal_weight, workspace.Power_AB, workspace.Hessian))
        {
            return false;
        }

        if (!QP.Init_From_Double(workspace.Hessian, workspace.QP_Workspace, max_iterations,
                                 primal_tolerance, dual_tolerance, warm_start))
        {
            return false;
        }

        A = a;
        B = b;
        Q = q;
        P = terminal_weight;
        memcpy(Power_AB, workspace.Power_AB, sizeof(Power_AB));
        U_Min = u_min;
        U_Max = u_max;
        X_Now = State();
        X_Min = State();
        X_Max = State();
        State_Mask = 0;

        for (int step = 0; step < Horizon; ++step)
        {
            Step_U_Min[step] = u_min;
            Step_U_Max[step] = u_max;
            Ref_Trajectory[step] = State();
            Prediction[step] = State();
            Predicted_U[step] = Input();
            for (int i = 0; i < State_Dim; ++i)
            {
                State_Box_Slot[step][i] = -1;
            }
        }
        for (int s = 0; s < Max_Inequalities; ++s)
        {
            Descs[s].Kind = CONSTRAINT_EMPTY;
            Descs[s].Step = 0;
            Descs[s].State_Index = 0;
            Descs[s].Lower = -INFINITY;
            Descs[s].Upper = INFINITY;
            Descs[s].Has_Control = false;
            memset(Descs[s].C_X, 0, sizeof(Descs[s].C_X));
            memset(Descs[s].C_U, 0, sizeof(Descs[s].C_U));
        }

        Apply_Input_Bounds_To_QP();
        Primal_Tol = primal_tolerance;
        Initialized = true;
        Prediction_Valid = false;
        Converged = false;
        Last_Iterations = 0;
        Last_Status = QP_NOT_INITIALIZED;
        Set_Fallback_Out();
        return true;
    }

    /** @brief 便捷初始化重载（仅当工作区 <= 2048 B 时启用，中大尺寸模板在编译期强制外部工作区）。 */
    template <bool Enable = ALLOW_STACK_INIT, typename Stack_Init_Guard<Enable && ALLOW_STACK_INIT>::Type = 0>
    bool Init(const State_Matrix &a, const Input_Model &b, const State_Matrix &q,
              const Input_Matrix &r, const State_Matrix &terminal_weight,
              const Input &u_min, const Input &u_max, uint32_t max_iterations = 64,
              double primal_tolerance = 1.0e-7, double dual_tolerance = 1.0e-9,
              bool warm_start = true)
    {
        Struct_Init_Workspace workspace;
        return Init(a, b, q, r, terminal_weight, u_min, u_max, workspace,
                    max_iterations, primal_tolerance, dual_tolerance, warm_start);
    }

    bool Set_Input_Bounds(const Input &u_min, const Input &u_max)
    {
        if (!Initialized || !Valid_Box(u_min, u_max))
        {
            return false;
        }
        U_Min = u_min;
        U_Max = u_max;
        for (int step = 0; step < Horizon; ++step)
        {
            Step_U_Min[step] = u_min;
            Step_U_Max[step] = u_max;
        }
        Apply_Input_Bounds_To_QP();
        return true;
    }

    /** @brief 更新指定预测步（0..Horizon-1）的输入上下界，不重分解 Hessian。 */
    bool Set_Input_Bounds_Step(int step, const Input &u_min, const Input &u_max)
    {
        if (!Initialized || step < 0 || step >= Horizon || !Valid_Box(u_min, u_max))
        {
            return false;
        }
        const int base = step * Control_Dim;
        for (int i = 0; i < Control_Dim; ++i)
        {
            if (!QP.Set_Variable_Bound_Double(base + i, (double) u_min.Data[i], (double) u_max.Data[i]))
            {
                return false;
            }
        }
        Step_U_Min[step] = u_min;
        Step_U_Max[step] = u_max;
        if (step == 0)
        {
            U_Min = u_min;
            U_Max = u_max;
        }
        return true;
    }

    /**
     * @brief 为 x_1..x_N 设置状态盒约束（mask 位 i 启用第 i 分量，mask=0 关闭状态盒）。
     * @note 相同 mask 仅刷新上下界，不重新凝聚行向量、不清空热启动。
     * @author zzm
     */
    bool Set_State_Bounds(const State &lower, const State &upper, uint32_t mask = ALL_STATES)
    {
        if (!Initialized || (mask & ~ALL_STATES) != 0 || !Valid_Box(lower, upper))
        {
            return false;
        }

        if (mask == State_Mask)
        {
            X_Min = lower;
            X_Max = upper;
            for (int step = 0; step < Horizon; ++step)
            {
                for (int i = 0; i < State_Dim; ++i)
                {
                    const int slot = State_Box_Slot[step][i];
                    if (slot >= 0)
                    {
                        Descs[slot].Lower = lower.Data[i];
                        Descs[slot].Upper = upper.Data[i];
                    }
                }
            }
            return true;
        }

        // 先统计新 mask 所需槽位数与当前可用槽位数（自定义槽保留不动）。
        int needed = 0;
        for (int i = 0; i < State_Dim; ++i)
        {
            if ((mask & ((uint32_t) 1 << i)) != 0)
            {
                needed += Horizon;
            }
        }
        int available = 0;
        for (int s = 0; s < Max_Inequalities; ++s)
        {
            if (Descs[s].Kind == CONSTRAINT_EMPTY || Descs[s].Kind == CONSTRAINT_STATE_BOX)
            {
                ++available;
            }
        }
        if (needed > available)
        {
            return false;
        }

        // 释放旧状态盒槽。
        for (int step = 0; step < Horizon; ++step)
        {
            for (int i = 0; i < State_Dim; ++i)
            {
                const int old_slot = State_Box_Slot[step][i];
                if (old_slot >= 0)
                {
                    Descs[old_slot].Kind = CONSTRAINT_EMPTY;
                    QP.Disable_Constraint(old_slot);
                    State_Box_Slot[step][i] = -1;
                }
            }
        }

        // 从高槽位向下分配新状态盒槽并写入凝聚行。
        int cursor = Max_Inequalities - 1;
        for (int step = 0; step < Horizon; ++step)
        {
            for (int i = 0; i < State_Dim; ++i)
            {
                if ((mask & ((uint32_t) 1 << i)) == 0)
                {
                    continue;
                }
                while (cursor >= 0 && Descs[cursor].Kind != CONSTRAINT_EMPTY)
                {
                    --cursor;
                }
                const int slot = cursor--;
                double row[VAR_DIM] = {};
                // x_{step+1} 对应 u_0..u_{step} 的系数为 (A^{step - j} B)[i, :]
                for (int j = 0; j <= step; ++j)
                {
                    const int d = step - j;
                    for (int u = 0; u < Control_Dim; ++u)
                    {
                        row[j * Control_Dim + u] = Power_AB[d][i][u];
                    }
                }
                if (!QP.Set_Constraint_Double(slot, row, (double) lower.Data[i], (double) upper.Data[i]))
                {
                    return false;
                }
                Descs[slot].Kind = CONSTRAINT_STATE_BOX;
                Descs[slot].Step = step + 1;
                Descs[slot].State_Index = i;
                Descs[slot].Lower = lower.Data[i];
                Descs[slot].Upper = upper.Data[i];
                Descs[slot].Has_Control = true;
                State_Box_Slot[step][i] = slot;
            }
        }

        X_Min = lower;
        X_Max = upper;
        State_Mask = mask;
        return true;
    }

    /**
     * @brief 在指定槽位设置或替换阶段耦合线性约束 lower <= c_x^T x_step + c_u^T u_step <= upper。
     * @param slot 槽位下标（0..Max_Inequalities-1），不得覆写当前启用的状态盒槽。
     * @param step 阶段下标（0..Horizon-1）；step=0 时仅含 u_0 系数，x_0 作为在线偏置处理。
     * @author zzm
     */
    bool Set_Stage_Constraint(int slot, int step, const State &c_x, const Input &c_u,
                              float lower, float upper)
    {
        if (!Initialized || slot < 0 || slot >= Max_Inequalities ||
            step < 0 || step >= Horizon || !c_x.Is_Finite() || !c_u.Is_Finite() ||
            !Valid_General_Bound(lower, upper) || Descs[slot].Kind == CONSTRAINT_STATE_BOX)
        {
            return false;
        }

        double row[VAR_DIM] = {};
        // step >= 1 时，c_x^T x_step 贡献至 u_0..u_{step-1}。
        for (int j = 0; j < step; ++j)
        {
            const int d = step - 1 - j;
            for (int u = 0; u < Control_Dim; ++u)
            {
                double sum = 0.0;
                for (int s = 0; s < State_Dim; ++s)
                {
                    sum += (double) c_x.Data[s] * Power_AB[d][s][u];
                }
                row[j * Control_Dim + u] = sum;
            }
        }
        bool has_u = step > 0;
        for (int u = 0; u < Control_Dim; ++u)
        {
            row[step * Control_Dim + u] += (double) c_u.Data[u];
            if (c_u.Data[u] != 0.0f)
            {
                has_u = true;
            }
        }

        if (!QP.Set_Constraint_Double(slot, row, (double) lower, (double) upper))
        {
            return false;
        }
        Descs[slot].Kind = CONSTRAINT_STAGE;
        Descs[slot].Step = step;
        Descs[slot].State_Index = 0;
        for (int s = 0; s < State_Dim; ++s)
        {
            Descs[slot].C_X[s] = c_x.Data[s];
        }
        for (int u = 0; u < Control_Dim; ++u)
        {
            Descs[slot].C_U[u] = c_u.Data[u];
        }
        Descs[slot].Lower = lower;
        Descs[slot].Upper = upper;
        Descs[slot].Has_Control = has_u;
        return true;
    }

    /**
     * @brief 在指定槽位设置或替换终端线性约束 lower <= c_f^T x_Horizon <= upper。
     * @author zzm
     */
    bool Set_Terminal_Constraint(int slot, const State &c_f, float lower, float upper)
    {
        if (!Initialized || slot < 0 || slot >= Max_Inequalities || !c_f.Is_Finite() ||
            !Valid_General_Bound(lower, upper) || Descs[slot].Kind == CONSTRAINT_STATE_BOX)
        {
            return false;
        }

        double row[VAR_DIM] = {};
        for (int j = 0; j < Horizon; ++j)
        {
            const int d = Horizon - 1 - j;
            for (int u = 0; u < Control_Dim; ++u)
            {
                double sum = 0.0;
                for (int s = 0; s < State_Dim; ++s)
                {
                    sum += (double) c_f.Data[s] * Power_AB[d][s][u];
                }
                row[j * Control_Dim + u] = sum;
            }
        }

        if (!QP.Set_Constraint_Double(slot, row, (double) lower, (double) upper))
        {
            return false;
        }
        Descs[slot].Kind = CONSTRAINT_TERMINAL;
        Descs[slot].Step = Horizon;
        Descs[slot].State_Index = 0;
        for (int s = 0; s < State_Dim; ++s)
        {
            Descs[slot].C_X[s] = c_f.Data[s];
        }
        memset(Descs[slot].C_U, 0, sizeof(Descs[slot].C_U));
        Descs[slot].Lower = lower;
        Descs[slot].Upper = upper;
        Descs[slot].Has_Control = true;
        return true;
    }

    /** @brief 仅更新指定自定义约束槽的上下界（O(1)，无需重算凝聚行或重分解 Hessian）。 */
    bool Set_Constraint_Bounds(int slot, float lower, float upper)
    {
        if (!Initialized || slot < 0 || slot >= Max_Inequalities ||
            !Valid_General_Bound(lower, upper) ||
            (Descs[slot].Kind != CONSTRAINT_STAGE && Descs[slot].Kind != CONSTRAINT_TERMINAL))
        {
            return false;
        }
        Descs[slot].Lower = lower;
        Descs[slot].Upper = upper;
        return true;
    }

    bool Clear_Constraint(int slot)
    {
        if (!Initialized || slot < 0 || slot >= Max_Inequalities ||
            Descs[slot].Kind == CONSTRAINT_STATE_BOX)
        {
            return false;
        }
        Descs[slot].Kind = CONSTRAINT_EMPTY;
        return QP.Disable_Constraint(slot);
    }

    void Clear_Custom_Constraints()
    {
        if (!Initialized)
        {
            return;
        }
        for (int s = 0; s < Max_Inequalities; ++s)
        {
            if (Descs[s].Kind == CONSTRAINT_STAGE || Descs[s].Kind == CONSTRAINT_TERMINAL)
            {
                Descs[s].Kind = CONSTRAINT_EMPTY;
                QP.Disable_Constraint(s);
            }
        }
    }

    void Set_Now(const State &state)
    {
        X_Now = state;
    }

    /** @brief 设置全预测时域共用常值参考状态（x_1..x_N 共用）。 */
    void Set_Ref(const State &reference)
    {
        for (int step = 0; step < Horizon; ++step)
        {
            Ref_Trajectory[step] = reference;
        }
    }

    /** @brief 设置逐步参考状态轨迹 refs[0..Horizon-1]，依次对应 x_1..x_N。 */
    bool Set_Ref_Trajectory(const State *refs, int length)
    {
        if (refs == NULL || length != Horizon)
        {
            return false;
        }
        for (int step = 0; step < Horizon; ++step)
        {
            if (!refs[step].Is_Finite())
            {
                return false;
            }
        }
        for (int step = 0; step < Horizon; ++step)
        {
            Ref_Trajectory[step] = refs[step];
        }
        return true;
    }

    void Reset_Warm_Start()
    {
        QP.Reset_Warm_Start();
        Prediction_Valid = false;
        Converged = false;
        Last_Iterations = 0;
    }

    /** @brief 求解当前控制周期的凝聚 QP；找到满足全部硬约束的最优序列返回 true。 @author zzm */
    bool TIM_Calculate_PeriodElapsedCallback()
    {
        Converged = false;
        Prediction_Valid = false;
        Last_Iterations = 0;

        if (!Initialized)
        {
            Last_Status = QP_NOT_INITIALIZED;
            Set_Fallback_Out();
            return false;
        }
        if (!X_Now.Is_Finite())
        {
            Last_Status = QP_INVALID_ARGUMENT;
            QP.Reset_Warm_Start();
            Set_Fallback_Out();
            return false;
        }
        for (int step = 0; step < Horizon; ++step)
        {
            if (!Ref_Trajectory[step].Is_Finite())
            {
                Last_Status = QP_INVALID_ARGUMENT;
                QP.Reset_Warm_Start();
                Set_Fallback_Out();
                return false;
            }
        }

        // 1. O(N) 计算零输入自由响应 x_free[0..Horizon]。
        double x_free[Horizon + 1][State_Dim];
        for (int i = 0; i < State_Dim; ++i)
        {
            x_free[0][i] = (double) X_Now.Data[i];
        }
        for (int step = 0; step < Horizon; ++step)
        {
            for (int i = 0; i < State_Dim; ++i)
            {
                double sum = 0.0;
                for (int j = 0; j < State_Dim; ++j)
                {
                    sum += (double) A[i][j] * x_free[step][j];
                }
                if (!isfinite(sum))
                {
                    Last_Status = QP_NUMERICAL_FAILURE;
                    QP.Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                x_free[step + 1][i] = sum;
            }
        }

        // 2. O(N) 伴随递推计算凝聚梯度 g = Gamma^T * Q_bar * (X_free - X_ref)。
        double p_adj[State_Dim];
        for (int i = 0; i < State_Dim; ++i)
        {
            double sum = 0.0;
            for (int j = 0; j < State_Dim; ++j)
            {
                sum += (double) P[i][j] * (x_free[Horizon][j] - (double) Ref_Trajectory[Horizon - 1].Data[j]);
            }
            p_adj[i] = sum;
        }
        double grad[VAR_DIM];
        for (int step = Horizon - 1; step >= 0; --step)
        {
            for (int u = 0; u < Control_Dim; ++u)
            {
                double sum = 0.0;
                for (int s = 0; s < State_Dim; ++s)
                {
                    sum += (double) B[s][u] * p_adj[s];
                }
                grad[step * Control_Dim + u] = sum;
            }
            if (step > 0)
            {
                double p_prev[State_Dim];
                for (int i = 0; i < State_Dim; ++i)
                {
                    double sum = 0.0;
                    for (int j = 0; j < State_Dim; ++j)
                    {
                        sum += (double) Q[i][j] * (x_free[step][j] - (double) Ref_Trajectory[step - 1].Data[j]);
                        sum += (double) A[j][i] * p_adj[j];
                    }
                    p_prev[i] = sum;
                }
                memcpy(p_adj, p_prev, sizeof(p_adj));
            }
        }

        // 3. 按当前自由响应更新所有活动约束槽的右端项偏置。
        for (int slot = 0; slot < Max_Inequalities; ++slot)
        {
            const Constraint_Desc &desc = Descs[slot];
            if (desc.Kind == CONSTRAINT_EMPTY)
            {
                continue;
            }
            double bias = 0.0;
            if (desc.Kind == CONSTRAINT_STATE_BOX)
            {
                bias = x_free[desc.Step][desc.State_Index];
            }
            else
            {
                for (int s = 0; s < State_Dim; ++s)
                {
                    bias += (double) desc.C_X[s] * x_free[desc.Step][s];
                }
            }
            const double lo = isfinite(desc.Lower) ? ((double) desc.Lower - bias) : -(double) INFINITY;
            const double hi = isfinite(desc.Upper) ? ((double) desc.Upper - bias) : (double) INFINITY;

            // step=0 且纯状态约束（c_u == 0）直接就地判定当前状态是否可行。
            if (desc.Kind == CONSTRAINT_STAGE && desc.Step == 0 && !desc.Has_Control)
            {
                if ((isfinite(lo) && lo > Primal_Tol) || (isfinite(hi) && hi < -Primal_Tol))
                {
                    Last_Status = QP_INFEASIBLE;
                    QP.Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                QP.Set_Constraint_Bounds_Double(slot, -(double) INFINITY, (double) INFINITY);
                continue;
            }
            if (!QP.Set_Constraint_Bounds_Double(slot, lo, hi))
            {
                Last_Status = QP_NUMERICAL_FAILURE;
                Set_Fallback_Out();
                return false;
            }
        }

        // 4. 调用双精度 DAQP 求解凝聚 QP。
        const bool ok = QP.Solve_Double(grad);
        Last_Iterations = QP.Get_Iterations();
        Last_Status = QP.Get_Status();
        if (!ok)
        {
            Set_Fallback_Out();
            return false;
        }

        // 5. 先转换并检查实际发布的 float 控制序列，再基于发布输入重递推轨迹并复核全部硬约束。
        double u_opt[VAR_DIM] = {};
        QP.Get_Out_Double(u_opt);
        Input cand_u[Horizon];
        for (int step = 0; step < Horizon; ++step)
        {
            for (int u = 0; u < Control_Dim; ++u)
            {
                const double val = u_opt[step * Control_Dim + u];
                if (!Fits_Float(val))
                {
                    Last_Status = QP_NUMERICAL_FAILURE;
                    QP.Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                const float lo = Step_U_Min[step].Data[u];
                const float hi = Step_U_Max[step].Data[u];
                float u_f = (float) val;
                if ((double) u_f < (double) lo - Primal_Tol || (double) u_f > (double) hi + Primal_Tol)
                {
                    Last_Status = QP_NUMERICAL_FAILURE;
                    QP.Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                if (u_f < lo)
                {
                    u_f = lo;
                }
                else if (u_f > hi)
                {
                    u_f = hi;
                }
                cand_u[step].Data[u] = u_f;
            }
        }

        double x_traj[Horizon + 1][State_Dim] = {};
        for (int i = 0; i < State_Dim; ++i)
        {
            x_traj[0][i] = (double) X_Now.Data[i];
        }
        State cand_pred[Horizon];
        for (int step = 0; step < Horizon; ++step)
        {
            for (int i = 0; i < State_Dim; ++i)
            {
                double sum = 0.0;
                for (int j = 0; j < State_Dim; ++j)
                {
                    sum += (double) A[i][j] * x_traj[step][j];
                }
                for (int u = 0; u < Control_Dim; ++u)
                {
                    sum += (double) B[i][u] * (double) cand_u[step].Data[u];
                }
                if (!Fits_Float(sum))
                {
                    Last_Status = QP_NUMERICAL_FAILURE;
                    QP.Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                x_traj[step + 1][i] = sum;
                cand_pred[step].Data[i] = (float) sum;
            }
        }

        // 复核所有活动状态盒、阶段耦合约束及终端约束是否在实际发布输入下满足硬容差。
        for (int slot = 0; slot < Max_Inequalities; ++slot)
        {
            const Constraint_Desc &desc = Descs[slot];
            if (desc.Kind == CONSTRAINT_EMPTY)
            {
                continue;
            }
            double val = 0.0;
            if (desc.Kind == CONSTRAINT_STATE_BOX)
            {
                val = x_traj[desc.Step][desc.State_Index];
            }
            else
            {
                for (int s = 0; s < State_Dim; ++s)
                {
                    val += (double) desc.C_X[s] * x_traj[desc.Step][s];
                }
                if (desc.Kind == CONSTRAINT_STAGE && desc.Has_Control)
                {
                    for (int u = 0; u < Control_Dim; ++u)
                    {
                        val += (double) desc.C_U[u] * (double) cand_u[desc.Step].Data[u];
                    }
                }
            }
            if (!isfinite(val) ||
                (isfinite(desc.Lower) && val < (double) desc.Lower - Primal_Tol) ||
                (isfinite(desc.Upper) && val > (double) desc.Upper + Primal_Tol))
            {
                Last_Status = QP_NUMERICAL_FAILURE;
                QP.Reset_Warm_Start();
                Set_Fallback_Out();
                return false;
            }
        }

        for (int step = 0; step < Horizon; ++step)
        {
            Predicted_U[step] = cand_u[step];
            Prediction[step] = cand_pred[step];
        }
        Out = Predicted_U[0];
        Converged = true;
        Prediction_Valid = true;
        return true;
    }

    const Input &Get_Out() const
    {
        return Out;
    }

    bool Is_Converged() const
    {
        return Converged;
    }

    bool Is_Initialized() const
    {
        return Initialized;
    }

    Enum_QP_Status Get_QP_Status() const
    {
        return Last_Status;
    }

    uint32_t Get_Iterations() const
    {
        return Last_Iterations;
    }

    uint32_t Get_Hessian_Factorizations() const
    {
        return QP.Get_Hessian_Factorizations();
    }

    /** @brief 读取预测状态，step 取 1..Horizon。 */
    bool Get_Predicted_State(int step, State &state) const
    {
        if (!Prediction_Valid || step < 1 || step > Horizon)
        {
            return false;
        }
        state = Prediction[step - 1];
        return true;
    }

    /** @brief 读取预测输入，step 取 0..Horizon-1（step=0 与 Get_Out 一致）。 */
    bool Get_Predicted_Input(int step, Input &input) const
    {
        if (!Prediction_Valid || step < 0 || step >= Horizon)
        {
            return false;
        }
        input = Predicted_U[step];
        return true;
    }

  private:
    enum Enum_Constraint_Kind
    {
        CONSTRAINT_EMPTY = 0,
        CONSTRAINT_STATE_BOX,
        CONSTRAINT_STAGE,
        CONSTRAINT_TERMINAL
    };

    struct Constraint_Desc
    {
        Enum_Constraint_Kind Kind;
        int Step;
        int State_Index;
        float C_X[State_Dim];
        float C_U[Control_Dim];
        float Lower;
        float Upper;
        bool Has_Control;
    };

    template <int Dim>
    static bool Valid_Box(const Class_Matrix_f32<Dim, 1> &lower,
                          const Class_Matrix_f32<Dim, 1> &upper)
    {
        for (int i = 0; i < Dim; ++i)
        {
            if (!isfinite(lower.Data[i]) || !isfinite(upper.Data[i]) || lower.Data[i] > upper.Data[i])
            {
                return false;
            }
        }
        return true;
    }

    static bool Valid_General_Bound(float lower, float upper)
    {
        if (isnan(lower) || isnan(upper) || lower > upper)
        {
            return false;
        }
        if ((isinf(lower) && lower > 0.0f) || (isinf(upper) && upper < 0.0f))
        {
            return false;
        }
        return true;
    }

    template <int Dim>
    static bool Valid_Weight(const Class_Matrix_f32<Dim, Dim> &matrix, bool semidefinite)
    {
        double factor[Dim][Dim] = {};
        double scale[Dim];
        for (int i = 0; i < Dim; ++i)
        {
            const float diagonal = matrix[i][i];
            if (!isfinite(diagonal) || diagonal < 0.0f)
            {
                return false;
            }
            scale[i] = sqrt((double) diagonal);
        }
        for (int i = 0; i < Dim; ++i)
        {
            for (int j = 0; j <= i; ++j)
            {
                const float entry = matrix[i][j];
                if (!isfinite(entry) || entry != matrix[j][i] ||
                    ((scale[i] == 0.0 || scale[j] == 0.0) && entry != 0.0f))
                {
                    return false;
                }
                double pivot = entry == 0.0f ? 0.0 : (double) entry / (scale[i] * scale[j]);
                for (int k = 0; k < j; ++k)
                {
                    pivot -= factor[i][k] * factor[j][k];
                }
                if (i == j)
                {
                    if (semidefinite && fabs(pivot) <= 1.0e-12)
                    {
                        factor[i][i] = 0.0;
                    }
                    else if (pivot > 0.0)
                    {
                        factor[i][i] = sqrt(pivot);
                    }
                    else
                    {
                        return false;
                    }
                }
                else if (factor[j][j] != 0.0)
                {
                    factor[i][j] = pivot / factor[j][j];
                }
                else if (fabs(pivot) > 1.0e-12)
                {
                    return false;
                }
            }
        }
        return true;
    }

    static bool Build_Condensed_Hessian(const State_Matrix &a, const Input_Model &b,
                                        const State_Matrix &q, const Input_Matrix &r,
                                        const State_Matrix &terminal_weight,
                                        double (&power_ab)[Horizon][State_Dim][Control_Dim],
                                        double (&hessian)[VAR_DIM * VAR_DIM])
    {
        // 计算 power_ab[d] = A^d * B (d = 0..Horizon-1)。
        for (int i = 0; i < State_Dim; ++i)
        {
            for (int u = 0; u < Control_Dim; ++u)
            {
                power_ab[0][i][u] = (double) b[i][u];
            }
        }
        for (int d = 1; d < Horizon; ++d)
        {
            for (int i = 0; i < State_Dim; ++i)
            {
                for (int u = 0; u < Control_Dim; ++u)
                {
                    double sum = 0.0;
                    for (int k = 0; k < State_Dim; ++k)
                    {
                        sum += (double) a[i][k] * power_ab[d - 1][k][u];
                    }
                    if (!isfinite(sum))
                    {
                        return false;
                    }
                    power_ab[d][i][u] = sum;
                }
            }
        }

        memset(hessian, 0, sizeof(double) * VAR_DIM * VAR_DIM);

        // 对角块加入控制权重 R。
        for (int step = 0; step < Horizon; ++step)
        {
            const int base = step * Control_Dim;
            for (int i = 0; i < Control_Dim; ++i)
            {
                for (int j = 0; j < Control_Dim; ++j)
                {
                    hessian[(base + i) * VAR_DIM + (base + j)] = (double) r[i][j];
                }
            }
        }

        // 累加各预测状态步 k = 1..Horizon 的贡献 (A^{k-1-i} B)^T W_k (A^{k-1-j} B)。
        for (int k = 1; k <= Horizon; ++k)
        {
            const State_Matrix &w = k == Horizon ? terminal_weight : q;
            for (int i = 0; i < k; ++i)
            {
                const int di = k - 1 - i;
                double w_ab_i[State_Dim][Control_Dim];
                for (int s = 0; s < State_Dim; ++s)
                {
                    for (int u = 0; u < Control_Dim; ++u)
                    {
                        double sum = 0.0;
                        for (int t = 0; t < State_Dim; ++t)
                        {
                            sum += (double) w[s][t] * power_ab[di][t][u];
                        }
                        w_ab_i[s][u] = sum;
                    }
                }
                for (int j = i; j < k; ++j)
                {
                    const int dj = k - 1 - j;
                    for (int ui = 0; ui < Control_Dim; ++ui)
                    {
                        for (int uj = 0; uj < Control_Dim; ++uj)
                        {
                            double sum = 0.0;
                            for (int s = 0; s < State_Dim; ++s)
                            {
                                sum += power_ab[dj][s][uj] * w_ab_i[s][ui];
                            }
                            const int row = i * Control_Dim + ui;
                            const int col = j * Control_Dim + uj;
                            hessian[row * VAR_DIM + col] += sum;
                            if (i != j)
                            {
                                hessian[col * VAR_DIM + row] += sum;
                            }
                        }
                    }
                }
            }
        }

        // 对称化校验。
        for (int i = 0; i < VAR_DIM; ++i)
        {
            for (int j = 0; j <= i; ++j)
            {
                const double avg = 0.5 * (hessian[i * VAR_DIM + j] + hessian[j * VAR_DIM + i]);
                if (!isfinite(avg))
                {
                    return false;
                }
                hessian[i * VAR_DIM + j] = avg;
                hessian[j * VAR_DIM + i] = avg;
            }
        }
        return true;
    }

    static bool Fits_Float(double x)
    {
        return isfinite(x) && fabs(x) <= (double) FLT_MAX;
    }

    void Apply_Input_Bounds_To_QP()
    {
        double lo[VAR_DIM] = {};
        double hi[VAR_DIM] = {};
        for (int step = 0; step < Horizon; ++step)
        {
            for (int u = 0; u < Control_Dim; ++u)
            {
                lo[step * Control_Dim + u] = (double) Step_U_Min[step].Data[u];
                hi[step * Control_Dim + u] = (double) Step_U_Max[step].Data[u];
            }
        }
        QP.Set_Variable_Bounds_Double(lo, hi);
    }

    void Set_Fallback_Out()
    {
        if (!Initialized)
        {
            Out = Input();
            return;
        }
        for (int i = 0; i < Control_Dim; ++i)
        {
            Out.Data[i] = Basic_Math_Constrain(0.0f, Step_U_Min[0].Data[i], Step_U_Max[0].Data[i]);
        }
    }

    Solver_Type QP;
    double Power_AB[Horizon][State_Dim][Control_Dim] = {};
    Constraint_Desc Descs[Max_Inequalities] = {};
    int State_Box_Slot[Horizon][State_Dim] = {};

    State_Matrix A;
    Input_Model B;
    State_Matrix Q;
    State_Matrix P;
    State X_Now;
    State X_Min;
    State X_Max;
    State Ref_Trajectory[Horizon];
    State Prediction[Horizon];
    Input Predicted_U[Horizon];
    Input Step_U_Min[Horizon];
    Input Step_U_Max[Horizon];
    Input U_Min;
    Input U_Max;
    Input Out;
    double Primal_Tol = 1.0e-7;
    uint32_t State_Mask = 0;
    uint32_t Last_Iterations = 0;
    Enum_QP_Status Last_Status = QP_NOT_INITIALIZED;
    bool Initialized = false;
    bool Converged = false;
    bool Prediction_Valid = false;
};

#endif
