/**
 * @file alg_mpc.h
 * @brief 定长线性与二阶锥 MPC，采用缓存 Riccati 递推与盒/球/摩擦锥 ADMM。
 */

#ifndef ALG_MPC_H
#define ALG_MPC_H

#include "alg_matrix.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/** @brief Class_MPC 支持的输入锥约束类型。 */
enum Enum_MPC_Input_Cone
{
    MPC_INPUT_CONE_NONE = 0,
    MPC_INPUT_CONE_BALL,
    MPC_INPUT_CONE_FRICTION
};

/**
 * @details x[k+1]=A*x[k]+B*u[k]。使用实际控制周期离散化，并围绕平衡点归一化。
 * 状态、参考和状态限幅使用同一坐标和量纲（如 rad、rad/s）；控制量与输入限幅
 * 同量纲（如 N·m 或 N）。选择半正定 Q、P 和正定 R。rho 与归一化权重同量级，
 * 调整 rho 和容差时同时观察状态与输入的原始、对偶残差。
 *
 * Init 分别缓存启用和停用状态投影时的增广 Riccati 系数，保留指定的终端权重；
 * 收敛到稳态的前缀可共用 K∞、P∞、C1、C2。启用输入球约束 ||v||_2 <= r 或
 * 摩擦锥约束 ||v||_2 <= mu * t (t >= 0) 时，将输入罚参数平分为 rho/2 分别作用于
 * 输入盒分裂与输入锥分裂，增广 Hessian 保持 R + rho*I + BᵀSB 不变，在线启停锥约束
 * 或调整半径、摩擦系数、盒限和状态掩码均无需重新分解。
 *
 * 状态盒作用于可优化的 x[1..N]。输出前先将输入投影到输入盒与输入锥交集，再用投影后
 * 的输入重新递推并检查实际预测，有限迭代时可沿上次可行序列或稳态反馈生成的可行序列
 * 回退；找不到满足全部启用硬约束的序列则返回 false。
 * Get_Out() 在失败时返回输入盒内最接近零的值（若启用锥且交集非空则返回交集锚点）。
 * Is_Converged() 单独报告 ADMM 容差。
 *
 * 在线计算与存储均随 Horizon 线性增长，最多 32 次 ADMM 迭代。实例建议静态存放（大型
 * 实例如 Control_Dim>=3 建议放在 .ram_d1_data），并优先调用带 Struct_Init_Workspace
 * 的 Init 重载以控制任务栈峰；Init 应在启动或配置阶段调用。
 * @see https://arxiv.org/abs/2310.16985
 * @see https://arxiv.org/abs/2403.18149
 * @code
 * static Class_MPC<2, 2, 10> mpc;
 * static Class_MPC<2, 2, 10>::Struct_Init_Workspace workspace;
 * const float a[] = {1.0f, 0.0f, 0.0f, 1.0f};
 * const float b[] = {0.1f, 0.0f, 0.0f, 0.1f};
 * const float q[] = {2.0f, 0.0f, 0.0f, 2.0f};
 * const float r[] = {0.1f, 0.0f, 0.0f, 0.1f};
 * const float low[] = {-2.0f, -2.0f}, high[] = {2.0f, 2.0f};
 * if (mpc.Init(Class_Matrix_f32<2, 2>(a), Class_Matrix_f32<2, 2>(b),
 *              Class_Matrix_f32<2, 2>(q), Class_Matrix_f32<2, 2>(r),
 *              Class_Matrix_f32<2, 2>(q), Class_Matrix_f32<2, 1>(low),
 *              Class_Matrix_f32<2, 1>(high), workspace))
 * {
 *     mpc.Set_Input_Ball(Class_MPC<2, 2, 10>::ALL_CONTROLS, 1.0f);
 *     const float sample[] = {0.5f, 0.5f};
 *     mpc.Set_Now(Class_Matrix_f32<2, 1>(sample));
 *     const bool feasible = mpc.TIM_Calculate_PeriodElapsedCallback();
 *     (void)feasible;
 * }
 * @endcode
 *
 * 令 \f$ e_k=x_k-x_{\rm ref},\ x_0=\mathrm{X\_Now},\ N=\mathrm{Horizon} \f$。跟踪代价与离散模型为
 * \f[
 * \begin{aligned}
 * J&=\tfrac12 e_N^TPe_N+\tfrac12\sum_{k=0}^{N-1}(e_k^TQe_k+u_k^TRu_k) \\
 * x_{k+1}&=Ax_k+Bu_k,\qquad u_{\min}\le u_k\le u_{\max},\qquad u_k\in\mathcal K
 * \end{aligned}
 * \f]
 * 摩擦锥 \f$ \mathcal K_\mu=\{(v,t):\|v\|_2\le\mu t,\ t\ge0\} \f$ 的精确欧氏投影（\f$ s=\|v\|_2,\ \mu>0 \f$）为
 * \f[
 * \Pi_{\mathcal K_\mu}(v,t)=
 * \begin{cases}
 * (v,t),&s\le\mu t\\
 * (0,0),&\mu s+t\le0\\
 * (\frac{\mu t^*}{s}v,t^*),&\text{其他},\quad t^*=\frac{\mu s+t}{1+\mu^2}
 * \end{cases}
 * \f]
 * 状态盒作用于启用分量的 \f$ x_1,\ldots,x_N \f$。验证后的首个输入成为输出；预测状态下标 k 对应 \f$ x_{k+1} \f$，预测输入下标 k 对应 \f$ u_k \f$。
 */
template <int State_Dim, int Control_Dim, int Horizon>
class Class_MPC
{
    static_assert(State_Dim >= 1 && State_Dim <= 6, "MPC supports 1 to 6 states");
    static_assert(Control_Dim >= 1 && Control_Dim <= 4, "MPC supports 1 to 4 inputs");
    static_assert(Horizon >= 1 && Horizon <= 25, "MPC supports 1 to 25 steps");

  public:
    using State = Class_Matrix_f32<State_Dim, 1>;
    using Input = Class_Matrix_f32<Control_Dim, 1>;
    using State_Matrix = Class_Matrix_f32<State_Dim, State_Dim>;
    using Input_Model = Class_Matrix_f32<State_Dim, Control_Dim>;
    using Input_Matrix = Class_Matrix_f32<Control_Dim, Control_Dim>;
    static constexpr uint32_t MAX_ITERATIONS = 32;
    static constexpr uint32_t ALL_STATES = ((uint32_t) 1 << State_Dim) - 1;
    static constexpr uint32_t ALL_CONTROLS = ((uint32_t) 1 << Control_Dim) - 1;

  private:
    using Gain = Class_Matrix_f32<Control_Dim, State_Dim>;

    struct Riccati_Stage
    {
        Gain K;          ///< 反馈增益，控制律为 u = -K*x - Feedforward。
        Input_Matrix C1; ///< 增广输入 Hessian 的逆，用于计算前馈。
    };

    struct Riccati_Cache
    {
        Riccati_Stage Stages[Horizon];
        Riccati_Stage Steady;
        State_Matrix P_Infinity;
        State_Matrix C2; ///< 稳态闭环矩阵 (A - B*K) 的转置，用于回推线性项。
        int Steady_Prefix;
    };

    struct Riccati_Work
    {
        double P[State_Dim][State_Dim];
        double K[Control_Dim][State_Dim];
        double C1[Control_Dim][Control_Dim];
    };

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
    /**
     * @brief Init 使用的定长临时工作区，可静态放在 .ram_d1_data 避免高维初始化占用任务栈。
     * @note 多个同规格实例在启动阶段可串行复用同一工作区。
     */
    struct Struct_Init_Workspace
    {
      private:
        friend class Class_MPC;
        Riccati_Cache Prepared[2];
        Riccati_Work Work;
        double Next_P[State_Dim][State_Dim];
    };

    static constexpr size_t MAX_STACK_INIT_WORKSPACE_BYTES = 2048;
    static constexpr bool ALLOW_STACK_INIT = sizeof(Struct_Init_Workspace) <= MAX_STACK_INIT_WORKSPACE_BYTES;

    /** @brief 使用外部工作区初始化 MPC，避免大尺寸模板在调用栈上分配缓存。 @author zzm */
    bool Init(const State_Matrix &a, const Input_Model &b, const State_Matrix &q,
              const Input_Matrix &r, const State_Matrix &terminal_weight,
              const Input &lower, const Input &upper, Struct_Init_Workspace &workspace,
              float rho = 1.0f, uint32_t max_iterations = 16, float tolerance = 1.0e-3f,
              bool warm_start = true)
    {
        if (!a.Is_Finite() || !b.Is_Finite() || !Valid_Bounds(lower, upper) ||
            !isfinite(rho) || rho <= 0.0f || !isfinite(tolerance) || tolerance <= 0.0f ||
            max_iterations == 0 || max_iterations > MAX_ITERATIONS ||
            !Valid_Weight(q, true) || !Valid_Weight(terminal_weight, true) || !Valid_Weight(r, false))
        {
            return false;
        }

        // 两套缓存全部构建成功后再替换配置，重配失败时保留旧配置。
        if (!Build_Cache(a, b, q, r, terminal_weight, rho, false, workspace.Prepared[0],
                         workspace.Work, workspace.Next_P) ||
            !Build_Cache(a, b, q, r, terminal_weight, rho, true, workspace.Prepared[1],
                         workspace.Work, workspace.Next_P))
        {
            return false;
        }

        Cache[0] = workspace.Prepared[0];
        Cache[1] = workspace.Prepared[1];
        A = a;
        B = b;
        Q = q;
        P = terminal_weight;
        U_Min = lower;
        U_Max = upper;
        X_Now = State();
        X_Ref = State();
        X_Min = State();
        X_Max = State();
        State_Mask = 0;
        Cone_Type = MPC_INPUT_CONE_NONE;
        Cone_Mask = 0;
        Cone_Normal_Index = -1;
        Cone_Param = 0.0f;
        Rho = rho;
        Tolerance = tolerance;
        Iteration_Limit = max_iterations;
        Warm_Start = warm_start;
        Initialized = true;
        Reset_Warm_Start();
        return true;
    }

    /**
     * @brief 兼容既有接口的便捷初始化重载（仅当工作区 <= 2048 B 时启用，高维实例在编译期强制使用外部工作区）。
     */
    template <bool Enable = ALLOW_STACK_INIT, typename Stack_Init_Guard<Enable && ALLOW_STACK_INIT>::Type = 0>
    bool Init(const State_Matrix &a, const Input_Model &b, const State_Matrix &q,
              const Input_Matrix &r, const State_Matrix &terminal_weight,
              const Input &lower, const Input &upper, float rho = 1.0f,
              uint32_t max_iterations = 16, float tolerance = 1.0e-3f, bool warm_start = true)
    {
        Struct_Init_Workspace workspace;
        return Init(a, b, q, r, terminal_weight, lower, upper, workspace,
                    rho, max_iterations, tolerance, warm_start);
    }

    bool Set_Input_Bounds(const Input &lower, const Input &upper)
    {
        if (!Initialized || !Valid_Bounds(lower, upper))
        {
            return false;
        }
        if (Cone_Type != MPC_INPUT_CONE_NONE)
        {
            Input anchor;
            if (!Compute_Anchor_For_Bounds(lower, upper, Cone_Type, Cone_Mask,
                                           Cone_Normal_Index, Cone_Param, anchor))
            {
                return false;
            }
        }
        U_Min = lower;
        U_Max = upper;
        Reset_Warm_Start();
        return true;
    }

    /** @brief mask 的第 i 位启用第 i 个状态分量；mask 为零时关闭状态盒。 */
    bool Set_State_Bounds(const State &lower, const State &upper, uint32_t mask = ALL_STATES)
    {
        if (!Initialized || (mask & ~ALL_STATES) != 0 || !Valid_Bounds(lower, upper))
        {
            return false;
        }
        X_Min = lower;
        X_Max = upper;
        State_Mask = mask;
        Reset_Warm_Start();
        return true;
    }

    /**
     * @brief 为输入子向量设置欧氏球约束 ||u_mask||_2 <= radius。
     * @note 无需重新分解 Riccati 缓存；若当前输入盒与该球交集为空则拒绝并保留旧配置。
     * @author zzm
     */
    bool Set_Input_Ball(uint32_t mask, float radius)
    {
        if (!Initialized || mask == 0 || (mask & ~ALL_CONTROLS) != 0 ||
            !isfinite(radius) || radius < 0.0f)
        {
            return false;
        }
        Input anchor;
        if (!Compute_Anchor_For(MPC_INPUT_CONE_BALL, mask, -1, radius, anchor))
        {
            return false;
        }
        Cone_Type = MPC_INPUT_CONE_BALL;
        Cone_Mask = mask;
        Cone_Normal_Index = -1;
        Cone_Param = radius;
        Reset_Warm_Start();
        return true;
    }

    /**
     * @brief 为输入子向量设置二阶摩擦锥约束 ||u_tangent||_2 <= mu * u[normal_index] 且 u[normal_index] >= 0。
     * @param tangent_mask 切向分量位掩码，非零且不得包含 normal_index。
     * @param normal_index 法向分量下标，范围 0..Control_Dim-1。
     * @param mu 摩擦系数（或锥张角正切），要求有限且 >= 0。
     * @note 无需重新分解 Riccati 缓存；若当前输入盒与该锥交集为空则拒绝并保留旧配置。
     * @author zzm
     */
    bool Set_Input_Friction_Cone(uint32_t tangent_mask, int normal_index, float mu)
    {
        if (!Initialized || tangent_mask == 0 || (tangent_mask & ~ALL_CONTROLS) != 0 ||
            normal_index < 0 || normal_index >= Control_Dim ||
            (tangent_mask & ((uint32_t) 1 << normal_index)) != 0 ||
            !isfinite(mu) || mu < 0.0f)
        {
            return false;
        }
        Input anchor;
        if (!Compute_Anchor_For(MPC_INPUT_CONE_FRICTION, tangent_mask, normal_index, mu, anchor))
        {
            return false;
        }
        Cone_Type = MPC_INPUT_CONE_FRICTION;
        Cone_Mask = tangent_mask;
        Cone_Normal_Index = normal_index;
        Cone_Param = mu;
        Reset_Warm_Start();
        return true;
    }

    /** @brief 关闭输入球/摩擦锥约束，恢复纯盒约束模式。 */
    void Clear_Input_Cone()
    {
        if (!Initialized)
        {
            return;
        }
        Cone_Type = MPC_INPUT_CONE_NONE;
        Cone_Mask = 0;
        Cone_Normal_Index = -1;
        Cone_Param = 0.0f;
        Reset_Warm_Start();
    }

    Enum_MPC_Input_Cone Get_Input_Cone_Type() const
    {
        return Cone_Type;
    }

    void Set_Now(const State &state)
    {
        X_Now = state;
    }

    void Set_Ref(const State &reference)
    {
        X_Ref = reference;
    }

    void Reset_Warm_Start()
    {
        Invalidate_Result();
        Iterations = 0;
        Seeded = false;
        Previous_Plan_Valid = false;
    }

    const Input &Get_Out() const
    {
        return Out;
    }

    bool Is_Converged() const
    {
        return Converged;
    }

    uint32_t Get_Iterations() const
    {
        return Iterations;
    }

    /** @brief 读取最近成功求解的实际预测状态，step 取 1..Horizon。 */
    bool Get_Predicted_State(int step, State &state) const
    {
        if (!Prediction_Valid || step < 1 || step > Horizon)
        {
            return false;
        }
        state = Prediction[step - 1];
        return true;
    }

    /** @brief 读取最近成功求解并认证的计划输入，step 取 0..Horizon-1（step=0 与 Get_Out 一致）。 @author zzm */
    bool Get_Predicted_Input(int step, Input &input) const
    {
        if (!Prediction_Valid || step < 0 || step >= Horizon)
        {
            return false;
        }
        input = Previous_Plan[step];
        return true;
    }

    /** @brief 求解当前控制周期的输入，找到满足全部启用硬约束的预测序列时返回 true。 @author zzm */
    bool TIM_Calculate_PeriodElapsedCallback()
    {
        Converged = false;
        Prediction_Valid = false;
        Iterations = 0;
        if (!Initialized || !X_Now.Is_Finite() || !X_Ref.Is_Finite())
        {
            return Fail();
        }
        Input anchor;
        if (Cone_Type != MPC_INPUT_CONE_NONE && !Compute_Anchor(anchor))
        {
            return Fail();
        }

        const State reference_gradient = (Q * X_Ref) * -1.0f;
        const State terminal_gradient = (P * X_Ref) * -1.0f;
        if (!reference_gradient.Is_Finite() || !terminal_gradient.Is_Finite())
        {
            return Fail();
        }
        if (!Warm_Start || !Seeded)
        {
            Reset_Iterates();
        }

        const Riccati_Cache &cache = Cache[State_Mask == 0 ? 0 : 1];
        while (Iterations < Iteration_Limit)
        {
            float primal = 0.0f;
            float dual = 0.0f;
            if (!Backward(cache, reference_gradient, terminal_gradient) || !Forward(cache, primal, dual))
            {
                return Fail();
            }
            ++Iterations;
            if (primal <= Tolerance && dual <= Tolerance)
            {
                Converged = true;
                break;
            }
        }

        // ADMM 的多组投影值可能尚未完全满足动力学或锥/盒交集。复算并认证实际轨迹后再公布输入。
        if (!Certify_Prediction(cache))
        {
            return Fail();
        }
        Out = Previous_Plan[0];
        Prediction_Valid = true;
        if (Warm_Start)
        {
            // 给下一周期准备沿时域左移的初值，末步沿用本周期末项。
            for (int step = 0; step + 1 < Horizon; ++step)
            {
                Projected_U[step] = Projected_U[step + 1];
                Dual_U[step] = Dual_U[step + 1];
                Projected_Cone[step] = Projected_Cone[step + 1];
                Dual_Cone[step] = Dual_Cone[step + 1];
                Projected_X[step] = Projected_X[step + 1];
                Dual_X[step] = Dual_X[step + 1];
            }
        }
        return true;
    }

  private:
    template <int Dim>
    static bool Valid_Bounds(const Class_Matrix_f32<Dim, 1> &lower,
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

    template <int Dim>
    static bool Valid_Weight(const Class_Matrix_f32<Dim, Dim> &matrix, bool semidefinite)
    {
        // 按对角尺度归一化，使分解的半正定容差适用于不同量纲的权重。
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
                    if (semidefinite && fabs(pivot) <= 1e-12)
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
                else if (fabs(pivot) > 1e-12)
                {
                    return false;
                }
            }
        }
        return true;
    }

    static bool Fits_Float(double value)
    {
        return isfinite(value) && fabs(value) <= (double) FLT_MAX;
    }

    static double Scaled_Mask_Norm(const Input &vector, uint32_t mask)
    {
        double max_abs = 0.0;
        for (int i = 0; i < Control_Dim; ++i)
        {
            if ((mask & ((uint32_t) 1 << i)) != 0)
            {
                const double a = fabs((double) vector.Data[i]);
                if (a > max_abs)
                {
                    max_abs = a;
                }
            }
        }
        if (max_abs == 0.0)
        {
            return 0.0;
        }
        double sum_sq = 0.0;
        for (int i = 0; i < Control_Dim; ++i)
        {
            if ((mask & ((uint32_t) 1 << i)) != 0)
            {
                const double ratio = (double) vector.Data[i] / max_abs;
                sum_sq += ratio * ratio;
            }
        }
        return max_abs * sqrt(sum_sq);
    }

    /**
     * 令 \f$ S=S_{k+1},\ \rho_u=\rho \f$；启用状态分裂时 \f$ \rho_x=\rho \f$，否则为零。
     * 终端递推从 \f$ S_N=P+\rho_x I \f$ 开始，通过 Cholesky 分解 \f$ H=LL^T \f$ 求解 \f$ C_1, K \f$：
     * \f[
     * \begin{aligned}
     * H&=R+\rho_u I+B^TSB=LL^T,\qquad G=B^TSA \\
     * H C_1&=I,\qquad H K=G \\
     * S_k&=Q+\rho_x I+A^TSA-G^TK
     * \end{aligned}
     * \f]
     */
    static bool Riccati_Step(const State_Matrix &a, const Input_Model &b, const State_Matrix &q,
                             const Input_Matrix &r, double rho_x, double rho_u,
                             const double (&next_p)[State_Dim][State_Dim], Riccati_Work &work)
    {
        double pa[State_Dim][State_Dim] = {};
        double pb[State_Dim][Control_Dim] = {};
        for (int i = 0; i < State_Dim; ++i)
        {
            for (int k = 0; k < State_Dim; ++k)
            {
                for (int j = 0; j < State_Dim; ++j)
                {
                    pa[i][j] += next_p[i][k] * (double) a[k][j];
                }
                for (int j = 0; j < Control_Dim; ++j)
                {
                    pb[i][j] += next_p[i][k] * (double) b[k][j];
                }
            }
        }
        double hessian[Control_Dim][Control_Dim];
        double gradient[Control_Dim][State_Dim] = {};
        double max_diag = 0.0;
        for (int i = 0; i < Control_Dim; ++i)
        {
            for (int j = 0; j < Control_Dim; ++j)
            {
                hessian[i][j] = (double) r[i][j] + (i == j ? rho_u : 0.0);
                for (int k = 0; k < State_Dim; ++k)
                {
                    hessian[i][j] += (double) b[k][i] * pb[k][j];
                }
            }
            if (!isfinite(hessian[i][i]) || hessian[i][i] <= 0.0)
            {
                return false;
            }
            max_diag = fmax(max_diag, hessian[i][i]);
            for (int k = 0; k < State_Dim; ++k)
            {
                for (int j = 0; j < State_Dim; ++j)
                {
                    gradient[i][j] += (double) b[k][i] * pa[k][j];
                }
            }
        }

        // 对称化后执行 Cholesky 分解 H = L * L^T（支持 1..4 维控制输入）。
        double lower[Control_Dim][Control_Dim] = {};
        const double pivot_floor = 1.0e-14 * max_diag;
        for (int i = 0; i < Control_Dim; ++i)
        {
            for (int j = 0; j <= i; ++j)
            {
                double sum = 0.5 * (hessian[i][j] + hessian[j][i]);
                for (int k = 0; k < j; ++k)
                {
                    sum -= lower[i][k] * lower[j][k];
                }
                if (i == j)
                {
                    if (!isfinite(sum) || sum <= pivot_floor)
                    {
                        return false;
                    }
                    lower[i][i] = sqrt(sum);
                }
                else
                {
                    lower[i][j] = sum / lower[j][j];
                    if (!isfinite(lower[i][j]))
                    {
                        return false;
                    }
                }
            }
        }

        // 逐列三角求解 H * C1 = I。
        for (int col = 0; col < Control_Dim; ++col)
        {
            double y[Control_Dim] = {};
            for (int i = col; i < Control_Dim; ++i)
            {
                double sum = i == col ? 1.0 : 0.0;
                for (int k = col; k < i; ++k)
                {
                    sum -= lower[i][k] * y[k];
                }
                y[i] = sum / lower[i][i];
            }
            for (int i = Control_Dim - 1; i >= 0; --i)
            {
                double sum = y[i];
                for (int k = i + 1; k < Control_Dim; ++k)
                {
                    sum -= lower[k][i] * work.C1[k][col];
                }
                work.C1[i][col] = sum / lower[i][i];
                if (!isfinite(work.C1[i][col]))
                {
                    return false;
                }
            }
        }
        for (int i = 0; i < Control_Dim; ++i)
        {
            for (int j = 0; j < i; ++j)
            {
                const double avg = 0.5 * (work.C1[i][j] + work.C1[j][i]);
                work.C1[i][j] = avg;
                work.C1[j][i] = avg;
            }
        }

        // 逐列三角求解 H * K = G。
        for (int col = 0; col < State_Dim; ++col)
        {
            double y[Control_Dim] = {};
            for (int i = 0; i < Control_Dim; ++i)
            {
                double sum = gradient[i][col];
                for (int k = 0; k < i; ++k)
                {
                    sum -= lower[i][k] * y[k];
                }
                y[i] = sum / lower[i][i];
            }
            for (int i = Control_Dim - 1; i >= 0; --i)
            {
                double sum = y[i];
                for (int k = i + 1; k < Control_Dim; ++k)
                {
                    sum -= lower[k][i] * work.K[k][col];
                }
                work.K[i][col] = sum / lower[i][i];
                if (!isfinite(work.K[i][col]))
                {
                    return false;
                }
            }
        }

        for (int i = 0; i < State_Dim; ++i)
        {
            for (int j = 0; j <= i; ++j)
            {
                double value = (double) q[i][j] + (i == j ? rho_x : 0.0);
                for (int k = 0; k < State_Dim; ++k)
                {
                    value += (double) a[k][i] * pa[k][j];
                }
                for (int k = 0; k < Control_Dim; ++k)
                {
                    value -= gradient[k][i] * work.K[k][j];
                }
                if (!Fits_Float(value))
                {
                    return false;
                }
                work.P[i][j] = work.P[j][i] = value;
            }
        }
        return true;
    }

    static bool Store_Stage(const Riccati_Work &work, Riccati_Stage &stage)
    {
        for (int i = 0; i < Control_Dim; ++i)
        {
            for (int j = 0; j < Control_Dim; ++j)
            {
                const double value = work.C1[i][j];
                if (!Fits_Float(value) || (i == j && (float) value <= 0.0f))
                {
                    return false;
                }
                stage.C1[i][j] = (float) value;
            }
            for (int j = 0; j < State_Dim; ++j)
            {
                const double value = work.K[i][j];
                if (!Fits_Float(value))
                {
                    return false;
                }
                stage.K[i][j] = (float) value;
            }
        }
        return true;
    }

    static bool Build_Cache(const State_Matrix &a, const Input_Model &b, const State_Matrix &q,
                            const Input_Matrix &r, const State_Matrix &terminal_weight,
                            float rho, bool split_state, Riccati_Cache &cache,
                            Riccati_Work &work, double (&next_p)[State_Dim][State_Dim])
    {
        // 启用状态投影时为完整状态向量加入增广项，各分量的盒界在投影阶段应用。
        const double rho_x = split_state ? (double) rho : 0.0;
        const double rho_u = (double) rho;
        memset(next_p, 0, sizeof(double) * State_Dim * State_Dim);
        bool converged = false;
        for (uint32_t iteration = 0; iteration < 32768; ++iteration)
        {
            if (!Riccati_Step(a, b, q, r, rho_x, rho_u, next_p, work))
            {
                return false;
            }
            double change = 0.0;
            double scale = 0.0;
            for (int i = 0; i < State_Dim; ++i)
            {
                for (int j = 0; j < State_Dim; ++j)
                {
                    change = fmax(change, fabs(work.P[i][j] - next_p[i][j]));
                    scale = fmax(scale, fabs(work.P[i][j]));
                    next_p[i][j] = work.P[i][j];
                }
            }
            if (change <= 1e-11 * scale)
            {
                converged = true;
                break;
            }
        }
        if (!converged || !Riccati_Step(a, b, q, r, rho_x, rho_u, next_p, work) ||
            !Store_Stage(work, cache.Steady))
        {
            return false;
        }
        for (int i = 0; i < State_Dim; ++i)
        {
            for (int j = 0; j < State_Dim; ++j)
            {
                cache.P_Infinity[i][j] = (float) next_p[i][j];
                double closed_loop = (double) a[j][i];
                for (int k = 0; k < Control_Dim; ++k)
                {
                    closed_loop -= (double) b[j][k] * work.K[k][i];
                }
                if (!Fits_Float(closed_loop))
                {
                    return false;
                }
                cache.C2[i][j] = (float) closed_loop;
                next_p[i][j] = (double) terminal_weight[i][j] + (i == j ? rho_x : 0.0);
            }
        }

        // 从指定终端代价回推。代价矩阵进入稳态矩阵的逐元素相对容差后，较早各步复用稳态系数。
        cache.Steady_Prefix = 0;
        for (int step = Horizon - 1; step >= 0; --step)
        {
            bool at_steady_state = true;
            for (int i = 0; i < State_Dim; ++i)
            {
                for (int j = 0; j < State_Dim; ++j)
                {
                    const double steady = (double) cache.P_Infinity[i][j];
                    const double scale = fmax(fabs(steady), fabs(next_p[i][j]));
                    at_steady_state = at_steady_state && fabs(next_p[i][j] - steady) <= 1e-8 * scale;
                }
            }
            if (at_steady_state)
            {
                cache.Steady_Prefix = step + 1;
                break;
            }
            if (!Riccati_Step(a, b, q, r, rho_x, rho_u, next_p, work) ||
                !Store_Stage(work, cache.Stages[step]))
            {
                return false;
            }
            memcpy(next_p, work.P, sizeof(double) * State_Dim * State_Dim);
        }
        return true;
    }

    /**
     * 令 d、z 为缩放对偶量与投影量；状态量按预测步编号（数组下标少一）。
     * 启用输入锥约束时平分输入罚参数 \f$ \rho_b=\rho_c=\rho/2 \f$，使增广 Hessian 保持不变：
     * \f[
     * \begin{aligned}
     * p_N&=-Px_{\rm ref}+\rho_x(d^x_N-z^x_N) \\
     * g_k&=\rho_b(d^u_k-z^u_k)+\rho_c(d^c_k-z^c_k),\qquad h_k=g_k+B^Tp_{k+1} \\
     * f_k&=C_{1,k}h_k,\qquad u_k=-K_kx_k-f_k \\
     * p_k&=-Qx_{\rm ref}+\rho_x(d^x_k-z^x_k)+A^Tp_{k+1}-K_k^Th_k,\quad k>0
     * \end{aligned}
     * \f]
     */
    bool Backward(const Riccati_Cache &cache, const State &reference, const State &terminal)
    {
        State p = terminal;
        const bool split_state = State_Mask != 0;
        const bool has_cone = Cone_Type != MPC_INPUT_CONE_NONE;
        const float rho_box = has_cone ? 0.5f * Rho : Rho;
        const float rho_cone = has_cone ? 0.5f * Rho : 0.0f;
        if (split_state)
        {
            p = p + (Dual_X[Horizon - 1] - Projected_X[Horizon - 1]) * Rho;
        }
        if (!p.Is_Finite())
        {
            return false;
        }
        for (int step = Horizon - 1; step >= 0; --step)
        {
            const bool steady = step < cache.Steady_Prefix;
            const Riccati_Stage &stage = steady ? cache.Steady : cache.Stages[step];
            Input input_gradient = (Dual_U[step] - Projected_U[step]) * rho_box;
            if (has_cone)
            {
                input_gradient = input_gradient + (Dual_Cone[step] - Projected_Cone[step]) * rho_cone;
            }
            Input rhs = input_gradient;
            for (int i = 0; i < Control_Dim; ++i)
            {
                for (int j = 0; j < State_Dim; ++j)
                {
                    rhs.Data[i] += B[j][i] * p.Data[j];
                }
            }
            Feedforward[step] = stage.C1 * rhs;
            if (!Feedforward[step].Is_Finite())
            {
                return false;
            }
            if (step == 0)
            {
                break;
            }

            State previous = reference;
            if (split_state)
            {
                previous = previous + (Dual_X[step - 1] - Projected_X[step - 1]) * Rho;
            }
            for (int i = 0; i < State_Dim; ++i)
            {
                for (int j = 0; j < State_Dim; ++j)
                {
                    previous.Data[i] += (steady ? cache.C2[i][j] : A[j][i]) * p.Data[j];
                }
                for (int j = 0; j < Control_Dim; ++j)
                {
                    const float gradient = steady ? input_gradient.Data[j] : rhs.Data[j];
                    previous.Data[i] -= stage.K[j][i] * gradient;
                }
            }
            if (!previous.Is_Finite())
            {
                return false;
            }
            p = previous;
        }
        return true;
    }

    bool Project_Scalar(float value, float lower, float upper, bool bounded, float rho_weight,
                        bool over_relax, float &projected, float &scaled_dual,
                        float &primal, float &dual) const
    {
        const float relaxed = over_relax ? value + 0.5f * (value - projected) : value;
        const float argument = relaxed + scaled_dual;
        if (!isfinite(argument))
        {
            return false;
        }
        const float next = bounded ? Basic_Math_Constrain(argument, lower, upper) : argument;
        const float difference = value - next;
        const float displacement = rho_weight * fabsf(next - projected);
        if (!isfinite(difference) || !isfinite(displacement))
        {
            return false;
        }
        primal = fmaxf(primal, fabsf(difference));
        dual = fmaxf(dual, displacement);
        projected = next;
        scaled_dual = argument - next;
        return isfinite(scaled_dual);
    }

    /** @brief 对输入向量执行球或摩擦锥的精确欧氏投影（未参与锥的分量保持不变）。 */
    static bool Project_Cone_Vector(const Input &argument, Enum_MPC_Input_Cone cone_type,
                                    uint32_t mask, int normal_index, float param, Input &out)
    {
        out = argument;
        if (cone_type == MPC_INPUT_CONE_NONE)
        {
            return out.Is_Finite();
        }
        if (cone_type == MPC_INPUT_CONE_BALL)
        {
            const double radius = (double) param;
            if (radius == 0.0)
            {
                for (int i = 0; i < Control_Dim; ++i)
                {
                    if ((mask & ((uint32_t) 1 << i)) != 0)
                    {
                        out.Data[i] = 0.0f;
                    }
                }
                return out.Is_Finite();
            }
            const double norm = Scaled_Mask_Norm(argument, mask);
            if (!isfinite(norm))
            {
                return false;
            }
            if (norm > radius && norm > 0.0)
            {
                const double scale = radius / norm;
                for (int i = 0; i < Control_Dim; ++i)
                {
                    if ((mask & ((uint32_t) 1 << i)) != 0)
                    {
                        out.Data[i] = (float) ((double) argument.Data[i] * scale);
                    }
                }
            }
            return out.Is_Finite();
        }

        // 摩擦锥：||v||_2 <= mu * t, t >= 0（使用原坐标系精确欧氏投影）。
        const double mu = (double) param;
        const double t = (double) argument.Data[normal_index];
        const double s = Scaled_Mask_Norm(argument, mask);
        if (!isfinite(t) || !isfinite(s))
        {
            return false;
        }
        if (mu == 0.0)
        {
            for (int i = 0; i < Control_Dim; ++i)
            {
                if ((mask & ((uint32_t) 1 << i)) != 0)
                {
                    out.Data[i] = 0.0f;
                }
            }
            out.Data[normal_index] = t > 0.0 ? (float) t : 0.0f;
            return out.Is_Finite();
        }
        if (t >= 0.0 && s <= mu * t)
        {
            return out.Is_Finite();
        }
        if (mu * s + t <= 0.0)
        {
            for (int i = 0; i < Control_Dim; ++i)
            {
                if ((mask & ((uint32_t) 1 << i)) != 0)
                {
                    out.Data[i] = 0.0f;
                }
            }
            out.Data[normal_index] = 0.0f;
            return out.Is_Finite();
        }
        const double t_star = (mu * s + t) / (1.0 + mu * mu);
        const double scale = s > 0.0 ? (mu * t_star) / s : 0.0;
        for (int i = 0; i < Control_Dim; ++i)
        {
            if ((mask & ((uint32_t) 1 << i)) != 0)
            {
                out.Data[i] = (float) ((double) argument.Data[i] * scale);
            }
        }
        out.Data[normal_index] = (float) t_star;
        return out.Is_Finite();
    }

    bool Forward(const Riccati_Cache &cache, float &primal, float &dual)
    {
        State state = X_Now;
        const bool has_cone = Cone_Type != MPC_INPUT_CONE_NONE;
        const bool over_relax = State_Mask != 0 && !has_cone;
        const float rho_box = has_cone ? 0.5f * Rho : Rho;
        const float rho_cone = has_cone ? 0.5f * Rho : 0.0f;

        for (int step = 0; step < Horizon; ++step)
        {
            const Riccati_Stage &stage = step < cache.Steady_Prefix ? cache.Steady : cache.Stages[step];
            const Input control = (stage.K * state + Feedforward[step]) * -1.0f;
            state = A * state + B * control;
            if (!control.Is_Finite() || !state.Is_Finite())
            {
                return false;
            }
            if (!has_cone)
            {
                for (int i = 0; i < Control_Dim; ++i)
                {
                    if (!Project_Scalar(control.Data[i], U_Min.Data[i], U_Max.Data[i], true,
                                        rho_box, over_relax, Projected_U[step].Data[i],
                                        Dual_U[step].Data[i], primal, dual))
                    {
                        return false;
                    }
                }
            }
            else
            {
                // 双分裂 ADMM：保留盒投影与锥投影的有符号位移，按分量合并 r_d = ||rho_b*dz_b + rho_c*dz_c||_∞。
                float dz_box[Control_Dim] = {};
                for (int i = 0; i < Control_Dim; ++i)
                {
                    const float argument = control.Data[i] + Dual_U[step].Data[i];
                    if (!isfinite(argument))
                    {
                        return false;
                    }
                    const float next_box = Basic_Math_Constrain(argument, U_Min.Data[i], U_Max.Data[i]);
                    const float difference = control.Data[i] - next_box;
                    const float dz = next_box - Projected_U[step].Data[i];
                    if (!isfinite(difference) || !isfinite(dz))
                    {
                        return false;
                    }
                    primal = fmaxf(primal, fabsf(difference));
                    dz_box[i] = dz;
                    Projected_U[step].Data[i] = next_box;
                    Dual_U[step].Data[i] = argument - next_box;
                    if (!isfinite(Dual_U[step].Data[i]))
                    {
                        return false;
                    }
                }

                Input argument;
                for (int i = 0; i < Control_Dim; ++i)
                {
                    argument.Data[i] = control.Data[i] + Dual_Cone[step].Data[i];
                }
                if (!argument.Is_Finite())
                {
                    return false;
                }
                Input next;
                if (!Project_Cone_Vector(argument, Cone_Type, Cone_Mask, Cone_Normal_Index, Cone_Param, next))
                {
                    return false;
                }
                for (int i = 0; i < Control_Dim; ++i)
                {
                    const float difference = control.Data[i] - next.Data[i];
                    const float dz_cone = next.Data[i] - Projected_Cone[step].Data[i];
                    const float combined_dual = fabsf(rho_box * dz_box[i] + rho_cone * dz_cone);
                    if (!isfinite(difference) || !isfinite(dz_cone) || !isfinite(combined_dual))
                    {
                        return false;
                    }
                    primal = fmaxf(primal, fabsf(difference));
                    dual = fmaxf(dual, combined_dual);
                    Projected_Cone[step].Data[i] = next.Data[i];
                    Dual_Cone[step].Data[i] = argument.Data[i] - next.Data[i];
                    if (!isfinite(Dual_Cone[step].Data[i]))
                    {
                        return false;
                    }
                }
            }
            if (State_Mask != 0)
            {
                for (int i = 0; i < State_Dim; ++i)
                {
                    if (!Project_Scalar(state.Data[i], X_Min.Data[i], X_Max.Data[i], State_Bounded(i),
                                        Rho, over_relax, Projected_X[step].Data[i],
                                        Dual_X[step].Data[i], primal, dual))
                    {
                        return false;
                    }
                }
            }
        }
        return true;
    }

    bool State_Bounded(int index) const
    {
        return (State_Mask & ((uint32_t) 1 << index)) != 0;
    }

    bool In_State_Box(const State &state) const
    {
        for (int i = 0; i < State_Dim; ++i)
        {
            if (State_Bounded(i) && (state.Data[i] < X_Min.Data[i] || state.Data[i] > X_Max.Data[i]))
            {
                return false;
            }
        }
        return true;
    }

    bool In_Input_Box(const Input &input) const
    {
        for (int i = 0; i < Control_Dim; ++i)
        {
            if (!isfinite(input.Data[i]) || input.Data[i] < U_Min.Data[i] || input.Data[i] > U_Max.Data[i])
            {
                return false;
            }
        }
        return true;
    }

    static bool In_Cone_For(const Input &input, Enum_MPC_Input_Cone cone_type,
                            uint32_t mask, int normal_index, float param)
    {
        if (cone_type == MPC_INPUT_CONE_NONE)
        {
            return true;
        }
        const double norm = Scaled_Mask_Norm(input, mask);
        if (!isfinite(norm))
        {
            return false;
        }
        if (cone_type == MPC_INPUT_CONE_BALL)
        {
            return norm <= (double) param;
        }
        const double t = (double) input.Data[normal_index];
        return isfinite(t) && t >= 0.0 && norm <= (double) param * t;
    }

    bool In_Input_Cone(const Input &input) const
    {
        return In_Cone_For(input, Cone_Type, Cone_Mask, Cone_Normal_Index, Cone_Param);
    }

    bool In_Input_Set(const Input &input) const
    {
        return In_Input_Box(input) && In_Input_Cone(input);
    }

    Input Clamp_Input_Box(const Input &input) const
    {
        Input out;
        for (int i = 0; i < Control_Dim; ++i)
        {
            out.Data[i] = Basic_Math_Constrain(input.Data[i], U_Min.Data[i], U_Max.Data[i]);
        }
        return out;
    }

    /** @brief 计算 Box ∩ Cone 交集存在性见证与凸二分内点锚点（摩擦锥取最大法向力以保证最大可行余量）。 */
    static bool Compute_Anchor_For_Bounds(const Input &u_min, const Input &u_max,
                                          Enum_MPC_Input_Cone cone_type, uint32_t mask,
                                          int normal_index, float param, Input &anchor)
    {
        for (int i = 0; i < Control_Dim; ++i)
        {
            anchor.Data[i] = Basic_Math_Constrain(0.0f, u_min.Data[i], u_max.Data[i]);
            if (!isfinite(anchor.Data[i]) || anchor.Data[i] < u_min.Data[i] || anchor.Data[i] > u_max.Data[i])
            {
                return false;
            }
        }
        if (cone_type == MPC_INPUT_CONE_FRICTION)
        {
            anchor.Data[normal_index] = u_max.Data[normal_index];
        }
        return In_Cone_For(anchor, cone_type, mask, normal_index, param);
    }

    bool Compute_Anchor_For(Enum_MPC_Input_Cone cone_type, uint32_t mask,
                            int normal_index, float param, Input &anchor) const
    {
        return Compute_Anchor_For_Bounds(U_Min, U_Max, cone_type, mask, normal_index, param, anchor);
    }

    bool Compute_Anchor(Input &anchor) const
    {
        return Compute_Anchor_For(Cone_Type, Cone_Mask, Cone_Normal_Index, Cone_Param, anchor);
    }

    /**
     * @brief 计算 Box ∩ Cone 内最近零点的默认输入（用于 ADMM 冷启动与失败回退）。
     * @details 摩擦锥下切向取盒内最近零点 v0，法向取 t0 = max(0, t_min, ||v0||/mu) 并按单精度向内舍入；
     *          零参考时避免输出最大法向力偏置。
     */
    bool Compute_Default_Input(Input &fallback) const
    {
        for (int i = 0; i < Control_Dim; ++i)
        {
            fallback.Data[i] = Basic_Math_Constrain(0.0f, U_Min.Data[i], U_Max.Data[i]);
        }
        if (Cone_Type == MPC_INPUT_CONE_NONE)
        {
            return In_Input_Box(fallback);
        }
        if (Cone_Type == MPC_INPUT_CONE_BALL)
        {
            return In_Input_Set(fallback);
        }

        // 摩擦锥：||v0||_2 <= mu * t, t >= 0, t in [U_Min[n], U_Max[n]]。
        const int n_idx = Cone_Normal_Index;
        const double t_min = (double) U_Min.Data[n_idx];
        const double t_max = (double) U_Max.Data[n_idx];
        const double mu = (double) Cone_Param;
        const double s0 = Scaled_Mask_Norm(fallback, Cone_Mask);
        if (!isfinite(s0))
        {
            return false;
        }
        double t_req = fmax(0.0, t_min);
        if (mu == 0.0)
        {
            if (s0 > 0.0)
            {
                return false;
            }
        }
        else if (s0 > 0.0)
        {
            const double needed = s0 / mu;
            if (!isfinite(needed))
            {
                return false;
            }
            t_req = fmax(t_req, needed);
        }
        if (t_req > t_max)
        {
            // 若因数值舍入略超 t_max，尝试直接检查最大法向锚点。
            return Compute_Anchor(fallback);
        }
        float t_val = Basic_Math_Constrain((float) t_req, U_Min.Data[n_idx], U_Max.Data[n_idx]);
        fallback.Data[n_idx] = t_val;
        // 若单精度向下舍入导致 ||v0|| > mu * t_val，则沿 U_Max 方向微步向内上取。
        for (int step = 0; step < 4 && !In_Input_Set(fallback) && t_val < U_Max.Data[n_idx]; ++step)
        {
            t_val = nextafterf(t_val, U_Max.Data[n_idx]);
            fallback.Data[n_idx] = t_val;
        }
        if (In_Input_Set(fallback))
        {
            return true;
        }
        return Compute_Anchor(fallback);
    }

    /**
     * @brief 将候选输入可行化到输入盒与输入锥的严格交集。
     * @details 先做短次交替投影逼近交集边界，若因单精度舍入仍微量越界，再沿指向交集锚点的
     *          凸线段二分求最大可行步长，保证最终浮点结果同时满足 In_Input_Box 与 In_Input_Cone。
     */
    bool Make_Input_Feasible(const Input &candidate, Input &feasible) const
    {
        if (!candidate.Is_Finite())
        {
            return false;
        }
        if (Cone_Type == MPC_INPUT_CONE_NONE)
        {
            feasible = Clamp_Input_Box(candidate);
            return In_Input_Box(feasible);
        }
        if (In_Input_Set(candidate))
        {
            feasible = candidate;
            return true;
        }

        Input current = Clamp_Input_Box(candidate);
        if (In_Input_Cone(current))
        {
            feasible = current;
            return true;
        }

        // 先交替投影逼近交集最近点，若在有限步内直接落入交集则立即返回。
        Input projected;
        for (int iter = 0; iter < 8; ++iter)
        {
            if (!Project_Cone_Vector(current, Cone_Type, Cone_Mask, Cone_Normal_Index, Cone_Param, projected))
            {
                return false;
            }
            if (In_Input_Set(projected))
            {
                feasible = projected;
                return true;
            }
            current = Clamp_Input_Box(projected);
            if (In_Input_Set(current))
            {
                feasible = current;
                return true;
            }
        }

        // 此时 current 位于输入盒内但微量越出锥界，沿到交集锚点的凸线段求最大可行点。
        Input anchor;
        if (!Compute_Anchor(anchor))
        {
            return false;
        }
        double low = 0.0;
        double high = 1.0;
        Input best = anchor;
        for (int iter = 0; iter < 28; ++iter)
        {
            const double mid = 0.5 * (low + high);
            Input trial;
            for (int i = 0; i < Control_Dim; ++i)
            {
                const double blended = (double) anchor.Data[i] +
                                       mid * ((double) current.Data[i] - (double) anchor.Data[i]);
                trial.Data[i] = Basic_Math_Constrain((float) blended, U_Min.Data[i], U_Max.Data[i]);
            }
            if (In_Input_Set(trial))
            {
                best = trial;
                low = mid;
            }
            else
            {
                high = mid;
            }
        }
        feasible = best;
        return In_Input_Set(feasible);
    }

    enum Enum_MPC_Plan
    {
        MPC_PLAN_ADMM,
        MPC_PLAN_SHIFTED,
        MPC_PLAN_FEEDBACK
    };

    enum Enum_MPC_Plan_Result
    {
        MPC_PLAN_VALID,
        MPC_PLAN_INFEASIBLE,
        MPC_PLAN_INVALID
    };

    Enum_MPC_Plan_Result Build_Plan(const Riccati_Cache &cache, Enum_MPC_Plan plan)
    {
        State state = X_Now;
        State center;
        const bool can_repair_2d = Control_Dim <= 2 && Cone_Type == MPC_INPUT_CONE_NONE;
        if (plan == MPC_PLAN_FEEDBACK)
        {
            for (int i = 0; i < State_Dim; ++i)
            {
                if (State_Bounded(i) && (X_Min.Data[i] >= 0.0f || X_Max.Data[i] <= 0.0f))
                {
                    center.Data[i] = 0.5f * X_Min.Data[i] + 0.5f * X_Max.Data[i];
                }
            }
        }
        for (int step = 0; step < Horizon; ++step)
        {
            Input control = Projected_U[step];
            if (plan == MPC_PLAN_SHIFTED)
            {
                control = Previous_Plan[step + 1 < Horizon ? step + 1 : step];
            }
            else if (plan == MPC_PLAN_FEEDBACK)
            {
                control = cache.Steady.K * (center - state);
                if (!control.Is_Finite())
                {
                    return MPC_PLAN_INVALID;
                }
            }

            const Input before_feasible = control;
            if (!Make_Input_Feasible(before_feasible, control))
            {
                return MPC_PLAN_INFEASIBLE;
            }
            if (plan == MPC_PLAN_ADMM)
            {
                for (int i = 0; i < Control_Dim; ++i)
                {
                    if (fabsf(control.Data[i] - before_feasible.Data[i]) > Tolerance)
                    {
                        Converged = false;
                    }
                }
            }

            const State base = A * state;
            state = base + B * control;
            if (!state.Is_Finite())
            {
                return MPC_PLAN_INVALID;
            }
            if (!In_State_Box(state))
            {
                if (!can_repair_2d)
                {
                    return MPC_PLAN_INFEASIBLE;
                }
                const Input nominal = control;
                const Enum_MPC_Plan_Result repair = Repair_Input(base, nominal, control, state);
                if (repair != MPC_PLAN_VALID)
                {
                    return repair;
                }
                for (int i = 0; i < Control_Dim; ++i)
                {
                    if (fabsf(control.Data[i] - nominal.Data[i]) > Tolerance)
                    {
                        Converged = false;
                    }
                }
            }
            // Riccati 递推已结束，复用前馈数组暂存经过核查的输入。
            Feedforward[step] = control;
            Prediction[step] = state;
        }
        return MPC_PLAN_VALID;
    }

    bool Certify_Prediction(const Riccati_Cache &cache)
    {
        // 每条候选序列都从当前状态重算。失败时依次尝试左移上一可行序列与稳态反馈。
        Enum_MPC_Plan_Result result = Build_Plan(cache, MPC_PLAN_ADMM);
        const bool repaired_plan = result == MPC_PLAN_INFEASIBLE;
        if (result == MPC_PLAN_INFEASIBLE && Previous_Plan_Valid)
        {
            Converged = false;
            result = Build_Plan(cache, MPC_PLAN_SHIFTED);
        }
        if (result == MPC_PLAN_INFEASIBLE)
        {
            Converged = false;
            result = Build_Plan(cache, MPC_PLAN_FEEDBACK);
        }
        if (result != MPC_PLAN_VALID)
        {
            return false;
        }
        if (repaired_plan && !Approach_ADMM_Plan())
        {
            return false;
        }
        for (int step = 0; step < Horizon; ++step)
        {
            Projected_U[step] = Feedforward[step];
            Projected_Cone[step] = Feedforward[step];
            Projected_X[step] = Prediction[step];
            Previous_Plan[step] = Feedforward[step];
        }
        Previous_Plan_Valid = true;
        return true;
    }

    Input Blend_Input(int step, const Input &target, float fraction) const
    {
        Input input = Feedforward[step] + (target - Feedforward[step]) * fraction;
        return Clamp_Input_Box(input);
    }

    // 线性动力学与凸输入集使可行序列到 ADMM 候选的连线只需一次递推即可求可行步长。
    bool Approach_ADMM_Plan()
    {
        Input target_plan[Horizon];
        for (int step = 0; step < Horizon; ++step)
        {
            if (!Make_Input_Feasible(Projected_U[step], target_plan[step]))
            {
                return true;
            }
        }

        float fraction = 1.0f;
        State difference;
        for (int step = 0; step < Horizon; ++step)
        {
            const Input delta = target_plan[step] - Feedforward[step];
            difference = A * difference + B * delta;
            if (!difference.Is_Finite())
            {
                return false;
            }
            for (int i = 0; i < State_Dim; ++i)
            {
                if (!State_Bounded(i) || difference.Data[i] == 0.0f)
                {
                    continue;
                }
                const float base = Prediction[step].Data[i];
                const float change = difference.Data[i];
                const float proposed = base + fraction * change;
                if (!isfinite(proposed))
                {
                    return false;
                }
                if (proposed < X_Min.Data[i] || proposed > X_Max.Data[i])
                {
                    const float boundary = change > 0.0f ? X_Max.Data[i] : X_Min.Data[i];
                    fraction = fmaxf(0.0f, (boundary - base) / change);
                }
            }
        }

        // 留出一次单精度舍入裕量；若实际复算仍失约，继续使用已核查的候选。
        fraction *= 0.99999f;
        for (int attempt = 0; attempt < 3 && fraction > 0.0f; ++attempt)
        {
            State state = X_Now;
            bool feasible = true;
            for (int step = 0; step < Horizon; ++step)
            {
                const Input blended = Blend_Input(step, target_plan[step], fraction);
                if (!In_Input_Set(blended))
                {
                    feasible = false;
                    break;
                }
                state = A * state + B * blended;
                if (!state.Is_Finite())
                {
                    return false;
                }
                if (!In_State_Box(state))
                {
                    feasible = false;
                    break;
                }
            }
            if (feasible)
            {
                state = X_Now;
                for (int step = 0; step < Horizon; ++step)
                {
                    Feedforward[step] = Blend_Input(step, target_plan[step], fraction);
                    state = A * state + B * Feedforward[step];
                    Prediction[step] = state;
                }
                break;
            }
            fraction *= 0.5f;
        }
        return true;
    }

    struct Half_Plane
    {
        float Normal[Control_Dim];
        float Bound;
    };

    // 仅用于 Control_Dim <= 2 且未启用锥约束时的单步精确几何修复。
    Enum_MPC_Plan_Result Repair_Input(const State &base, const Input &nominal,
                                      Input &corrected, State &state) const
    {
        for (int attempt = 0; attempt < 2; ++attempt)
        {
            Half_Plane planes[2 * (State_Dim + Control_Dim)];
            int count = 0;
            for (int i = 0; i < Control_Dim; ++i)
            {
                Half_Plane upper = {}, lower = {};
                upper.Normal[i] = 1.0f;
                lower.Normal[i] = -1.0f;
                upper.Bound = U_Max.Data[i];
                lower.Bound = -U_Min.Data[i];
                planes[count++] = upper;
                planes[count++] = lower;
            }
            for (int i = 0; i < State_Dim; ++i)
            {
                if (!State_Bounded(i))
                {
                    continue;
                }
                float lower = X_Min.Data[i] - base.Data[i];
                float upper = X_Max.Data[i] - base.Data[i];
                if (!isfinite(lower) || !isfinite(upper))
                {
                    return MPC_PLAN_INVALID;
                }
                if (attempt == 0)
                {
                    const float margin = 8.0f * FLT_EPSILON *
                                         fmaxf(fabsf(base.Data[i]), fmaxf(fabsf(X_Min.Data[i]), fabsf(X_Max.Data[i])));
                    if (lower + margin < upper - margin)
                    {
                        lower += margin;
                        upper -= margin;
                    }
                }
                Half_Plane lo = {}, hi = {};
                for (int j = 0; j < Control_Dim; ++j)
                {
                    lo.Normal[j] = -B[i][j];
                    hi.Normal[j] = B[i][j];
                }
                lo.Bound = -lower;
                hi.Bound = upper;
                planes[count++] = lo;
                planes[count++] = hi;
            }

            float best_distance = INFINITY;
            for (int i = 0; i < count; ++i)
            {
                const Half_Plane &edge = planes[i];
                Input candidate = nominal;
                if (Control_Dim == 1)
                {
                    if (edge.Normal[0] == 0.0f)
                    {
                        continue;
                    }
                    candidate.Data[0] = edge.Bound / edge.Normal[0];
                }
                else
                {
                    const float scale = fmaxf(fabsf(edge.Normal[0]), fabsf(edge.Normal[1]));
                    if (scale == 0.0f)
                    {
                        continue;
                    }
                    const float n0 = edge.Normal[0] / scale;
                    const float n1 = edge.Normal[1] / scale;
                    const float norm = n0 * n0 + n1 * n1;
                    const float correction = (edge.Bound / scale -
                                              n0 * nominal.Data[0] - n1 * nominal.Data[1]) /
                                             norm;
                    candidate.Data[0] += n0 * correction;
                    candidate.Data[1] += n1 * correction;
                    if (!candidate.Is_Finite())
                    {
                        return MPC_PLAN_INVALID;
                    }
                    float t_min = -INFINITY;
                    float t_max = INFINITY;
                    bool feasible_edge = true;
                    for (int j = 0; j < count; ++j)
                    {
                        if (j == i)
                        {
                            continue;
                        }
                        const Half_Plane &limit = planes[j];
                        const float divisor = limit.Normal[1] * n0 - limit.Normal[0] * n1;
                        const float remainder = limit.Bound - limit.Normal[0] * candidate.Data[0] -
                                                limit.Normal[1] * candidate.Data[1];
                        if (!isfinite(divisor) || !isfinite(remainder))
                        {
                            return MPC_PLAN_INVALID;
                        }
                        if (divisor != 0.0f)
                        {
                            const float bound = remainder / divisor;
                            if (!isfinite(bound))
                            {
                                return MPC_PLAN_INVALID;
                            }
                            if (divisor > 0.0f)
                            {
                                t_max = fminf(t_max, bound);
                            }
                            else
                            {
                                t_min = fmaxf(t_min, bound);
                            }
                        }
                        else if (remainder < 0.0f)
                        {
                            feasible_edge = false;
                            break;
                        }
                    }
                    if (!feasible_edge || t_min > t_max)
                    {
                        continue;
                    }
                    const float tangent = Basic_Math_Constrain(0.0f, t_min, t_max);
                    candidate.Data[0] -= n1 * tangent;
                    candidate.Data[1] += n0 * tangent;
                }

                if (!candidate.Is_Finite())
                {
                    return MPC_PLAN_INVALID;
                }
                float distance = 0.0f;
                for (int j = 0; j < Control_Dim; ++j)
                {
                    candidate.Data[j] = Basic_Math_Constrain(candidate.Data[j], U_Min.Data[j], U_Max.Data[j]);
                    distance = hypotf(distance, candidate.Data[j] - nominal.Data[j]);
                }
                const State next = base + B * candidate;
                if (!isfinite(distance) || !next.Is_Finite())
                {
                    return MPC_PLAN_INVALID;
                }
                if (distance < best_distance && In_State_Box(next))
                {
                    corrected = candidate;
                    state = next;
                    best_distance = distance;
                }
            }
            if (isfinite(best_distance))
            {
                return MPC_PLAN_VALID;
            }
        }
        return MPC_PLAN_INFEASIBLE;
    }

    void Reset_Iterates()
    {
        Input initial;
        if (!Compute_Default_Input(initial))
        {
            for (int i = 0; i < Control_Dim; ++i)
            {
                initial.Data[i] = Basic_Math_Constrain(0.0f, U_Min.Data[i], U_Max.Data[i]);
            }
        }
        State initial_state;
        for (int i = 0; i < State_Dim; ++i)
        {
            if (State_Bounded(i))
            {
                initial_state.Data[i] = Basic_Math_Constrain(0.0f, X_Min.Data[i], X_Max.Data[i]);
            }
        }
        for (int step = 0; step < Horizon; ++step)
        {
            Projected_U[step] = initial;
            Dual_U[step] = Input();
            Projected_Cone[step] = initial;
            Dual_Cone[step] = Input();
            Projected_X[step] = initial_state;
            Dual_X[step] = State();
        }
        Seeded = true;
    }

    void Invalidate_Result()
    {
        Converged = false;
        Prediction_Valid = false;
        Input fallback;
        if (Compute_Default_Input(fallback))
        {
            Out = fallback;
            return;
        }
        for (int i = 0; i < Control_Dim; ++i)
        {
            Out.Data[i] = Basic_Math_Constrain(0.0f, U_Min.Data[i], U_Max.Data[i]);
        }
    }

    bool Fail()
    {
        Invalidate_Result();
        Seeded = false;
        Previous_Plan_Valid = false;
        return false;
    }

    Riccati_Cache Cache[2];
    State_Matrix A;
    Input_Model B;
    State_Matrix Q;
    State_Matrix P;
    State X_Now;
    State X_Ref;
    State X_Min;
    State X_Max;
    State Projected_X[Horizon];
    State Dual_X[Horizon];
    State Prediction[Horizon];
    Input Projected_U[Horizon];
    Input Dual_U[Horizon];
    Input Projected_Cone[Horizon];
    Input Dual_Cone[Horizon];
    Input Feedforward[Horizon];
    Input Previous_Plan[Horizon];
    Input U_Min;
    Input U_Max;
    Input Out;
    float Rho = 0.0f;
    float Tolerance = 0.0f;
    uint32_t State_Mask = 0;
    Enum_MPC_Input_Cone Cone_Type = MPC_INPUT_CONE_NONE;
    uint32_t Cone_Mask = 0;
    int Cone_Normal_Index = -1;
    float Cone_Param = 0.0f;
    uint32_t Iteration_Limit = 0;
    uint32_t Iterations = 0;
    bool Initialized = false;
    bool Warm_Start = true;
    bool Converged = false;
    bool Seeded = false;
    bool Prediction_Valid = false;
    bool Previous_Plan_Valid = false;
};

#endif
