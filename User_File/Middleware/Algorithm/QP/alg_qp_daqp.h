/**
 * @file alg_qp_daqp.h
 * @brief 定长严格凸二次规划对偶有效集求解器（DAQP，内部双精度核心）。
 */

#ifndef ALG_QP_DAQP_H
#define ALG_QP_DAQP_H

#include "alg_matrix.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/** @brief Class_QP_DAQP 求解状态。 */
enum Enum_QP_Status
{
    QP_NOT_INITIALIZED = 0,
    QP_OPTIMAL,
    QP_INVALID_ARGUMENT,
    QP_NOT_POSITIVE_DEFINITE,
    QP_INFEASIBLE,
    QP_MAX_ITERATIONS,
    QP_NUMERICAL_FAILURE
};

/**
 * @brief Reusable, 定长严格凸 QP 对偶有效集求解器（DAQP）。
 * @details 求解问题：
 * \f[
 * \begin{aligned}
 * \min_{z \in \mathbb{R}^n}\quad &\frac{1}{2} z^T H z + g^T z \\
 * \text{s.t.}\quad &l_z \le z \le u_z, \qquad l_a \le A z \le u_a
 * \end{aligned}
 * \f]
 * 其中 \f$ H \succ 0 \f$。Init 阶段对 \f$ H = R^T R \f$ 执行双精度 Cholesky 分解并预白化变量界；
 * 在线通过白化坐标 \f$ w = R z + R^{-T} g \f$ 转化为最近点问题，维护活动集 Gram 矩阵
 * \f$ Q_W Q_W^T = L D L^T \f$ 的边框扩展与秩一删除更新。
 *
 * 外部常用接口使用 float 与 Class_Matrix_f32，内部 Cholesky、白化约束、LDLᵀ 与 KKT 核查
 * 全部采用 double，以在 STM32H7 硬件双精度 FPU 上保持高条件数鲁棒性。同时提供 *_Double 接口
 * 供上层算法（如 Class_MPC_DAQP）端到端双精度调用。
 *
 * - 支持简单变量双边上下界与一般双边线性不等式（上下界相等自动按等式约束处理）。
 * - 线性相关活动约束经对偶零空间方向做最小比值置换；仅在验证 Farkas 不可行证据后
 *   返回 QP_INFEASIBLE，数值退化返回 QP_NUMERICAL_FAILURE。
 * - 默认开启活动集热启动；出现零步长停滞自动切换 Bland 确定性编号规则防循环。
 * - 大规模实例（如 Var_Dim >= 16）建议静态存放于 .ram_d1_data，运行期零堆分配。
 * @see https://arxiv.org/abs/2103.16236
 * @see https://arxiv.org/abs/2603.09342
 * @code
 * static Class_QP_DAQP<2, 2> qp;
 * const float h_data[] = {2.0f, 0.0f, 0.0f, 2.0f};
 * const float g_data[] = {-4.0f, -4.0f};
 * const float lo[] = {-2.0f, -2.0f}, hi[] = {2.0f, 2.0f};
 * const float row[] = {1.0f, 1.0f};
 * if (qp.Init(Class_Matrix_f32<2, 2>(h_data)) &&
 *     qp.Set_Variable_Bounds(Class_Matrix_f32<2, 1>(lo), Class_Matrix_f32<2, 1>(hi)) &&
 *     qp.Set_Constraint(0, Class_Matrix_f32<2, 1>(row), -INFINITY, 1.0f))
 * {
 *     const bool ok = qp.Solve(Class_Matrix_f32<2, 1>(g_data));
 *     (void)ok;
 * }
 * @endcode
 */
template <int Var_Dim, int Constraint_Dim>
class Class_QP_DAQP
{
    static_assert(Var_Dim >= 1 && Var_Dim <= 32, "DAQP supports 1 to 32 variables");
    static_assert(Constraint_Dim >= 1 && Constraint_Dim <= 80, "DAQP supports 1 to 80 general constraints");

  private:
    static constexpr int TRI_SIZE = (Var_Dim * (Var_Dim + 1)) / 2;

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
    using Vector = Class_Matrix_f32<Var_Dim, 1>;
    using Hessian_Matrix = Class_Matrix_f32<Var_Dim, Var_Dim>;
    static constexpr uint32_t MAX_ITERATIONS_HARD_LIMIT = 128;
    static constexpr int TOTAL_CONSTRAINTS = Var_Dim + Constraint_Dim;

    /** @brief Init 阶段 Cholesky 预分解使用的临时工作区，高维实例可静态放置避免任务栈超限。 */
    struct Struct_Init_Workspace
    {
      private:
        friend class Class_QP_DAQP;
        double R_Candidate[TRI_SIZE];
    };

    static constexpr size_t MAX_STACK_INIT_WORKSPACE_BYTES = 2048;
    static constexpr bool ALLOW_STACK_INIT = sizeof(Struct_Init_Workspace) <= MAX_STACK_INIT_WORKSPACE_BYTES;

    /** @brief 使用外部工作区和 float 矩阵初始化严格凸 Hessian（无大栈缓冲，重配失败不破坏旧配置）。 @author zzm */
    bool Init(const Hessian_Matrix &hessian, Struct_Init_Workspace &workspace,
              uint32_t max_iterations = 64, double primal_tolerance = 1.0e-7,
              double dual_tolerance = 1.0e-9, bool warm_start = true)
    {
        return Init_From_Row_Major(hessian.Data, workspace.R_Candidate,
                                   max_iterations, primal_tolerance, dual_tolerance, warm_start);
    }

    /** @brief 使用外部工作区和行主序 double Hessian 初始化（保留完整双精度，重配失败不破坏旧配置）。 @author zzm */
    bool Init_From_Double(const double *hessian_row_major, Struct_Init_Workspace &workspace,
                          uint32_t max_iterations = 64, double primal_tolerance = 1.0e-7,
                          double dual_tolerance = 1.0e-9, bool warm_start = true)
    {
        return Init_From_Row_Major(hessian_row_major, workspace.R_Candidate,
                                   max_iterations, primal_tolerance, dual_tolerance, warm_start);
    }

    /** @brief 便捷 float Hessian 初始化（仅当工作区 <= 2048 B 时启用，Var_Dim >= 23 强制外部工作区）。 @author zzm */
    template <bool Enable = ALLOW_STACK_INIT, typename Stack_Init_Guard<Enable && ALLOW_STACK_INIT>::Type = 0>
    bool Init(const Hessian_Matrix &hessian, uint32_t max_iterations = 64,
              double primal_tolerance = 1.0e-7, double dual_tolerance = 1.0e-9,
              bool warm_start = true)
    {
        Struct_Init_Workspace workspace;
        return Init(hessian, workspace, max_iterations, primal_tolerance, dual_tolerance, warm_start);
    }

    /** @brief 便捷行主序 double Hessian 初始化（仅当工作区 <= 2048 B 时启用，Var_Dim >= 23 强制外部工作区）。 @author zzm */
    template <bool Enable = ALLOW_STACK_INIT, typename Stack_Init_Guard<Enable && ALLOW_STACK_INIT>::Type = 0>
    bool Init_From_Double(const double *hessian_row_major, uint32_t max_iterations = 64,
                          double primal_tolerance = 1.0e-7, double dual_tolerance = 1.0e-9,
                          bool warm_start = true)
    {
        Struct_Init_Workspace workspace;
        return Init_From_Double(hessian_row_major, workspace, max_iterations, primal_tolerance, dual_tolerance, warm_start);
    }

    /** @brief 清空全部一般线性约束（保留 Hessian 与简单变量界）。 */
    void Clear_Constraints()
    {
        for (int r = 0; r < Constraint_Dim; ++r)
        {
            const int idx = Var_Dim + r;
            Enabled[idx] = false;
            Is_Equality[idx] = false;
            Lower[idx] = -(double) INFINITY;
            Upper[idx] = (double) INFINITY;
            Scale_A[r] = 0.0;
            memset(M_A[r], 0, sizeof(M_A[r]));
            memset(A_Original[r], 0, sizeof(A_Original[r]));
        }
        Reset_Warm_Start();
    }

    /** @brief 设置全部变量的简单双边上下界（允许 -INFINITY / +INFINITY 表示单边无界）。 */
    bool Set_Variable_Bounds(const Vector &lower, const Vector &upper)
    {
        double lo[Var_Dim];
        double hi[Var_Dim];
        for (int i = 0; i < Var_Dim; ++i)
        {
            lo[i] = (double) lower.Data[i];
            hi[i] = (double) upper.Data[i];
        }
        return Set_Variable_Bounds_Double(lo, hi);
    }

    bool Set_Variable_Bounds_Double(const double *lower, const double *upper)
    {
        if (!Initialized || lower == NULL || upper == NULL)
        {
            return false;
        }
        for (int i = 0; i < Var_Dim; ++i)
        {
            if (!Valid_Bound_Pair(lower[i], upper[i]))
            {
                return false;
            }
        }
        for (int i = 0; i < Var_Dim; ++i)
        {
            Lower[i] = lower[i];
            Upper[i] = upper[i];
            Enabled[i] = isfinite(lower[i]) || isfinite(upper[i]);
            Is_Equality[i] = isfinite(lower[i]) && isfinite(upper[i]) && lower[i] == upper[i];
        }
        return true;
    }

    bool Set_Variable_Bound(int index, float lower, float upper)
    {
        return Set_Variable_Bound_Double(index, (double) lower, (double) upper);
    }

    bool Set_Variable_Bound_Double(int index, double lower, double upper)
    {
        if (!Initialized || index < 0 || index >= Var_Dim || !Valid_Bound_Pair(lower, upper))
        {
            return false;
        }
        Lower[index] = lower;
        Upper[index] = upper;
        Enabled[index] = isfinite(lower) || isfinite(upper);
        Is_Equality[index] = isfinite(lower) && isfinite(upper) && lower == upper;
        return true;
    }

    /** @brief 设置或替换第 row 条一般双边线性约束 lower <= normal^T z <= upper。 */
    bool Set_Constraint(int row, const Vector &normal, float lower, float upper)
    {
        double n_double[Var_Dim];
        for (int i = 0; i < Var_Dim; ++i)
        {
            n_double[i] = (double) normal.Data[i];
        }
        return Set_Constraint_Double(row, n_double, (double) lower, (double) upper);
    }

    bool Set_Constraint_Double(int row, const double *normal, double lower, double upper)
    {
        if (!Initialized || row < 0 || row >= Constraint_Dim || normal == NULL ||
            !Valid_Bound_Pair(lower, upper))
        {
            return false;
        }
        for (int i = 0; i < Var_Dim; ++i)
        {
            if (!isfinite(normal[i]))
            {
                return false;
            }
        }

        double whitened[Var_Dim];
        Solve_R_Transpose(normal, whitened);
        const double norm = Scaled_Norm(whitened, Var_Dim);
        if (!isfinite(norm))
        {
            return false;
        }

        const int idx = Var_Dim + row;
        for (int i = 0; i < Var_Dim; ++i)
        {
            A_Original[row][i] = normal[i];
        }
        if (norm > 0.0)
        {
            const double inv_norm = 1.0 / norm;
            for (int i = 0; i < Var_Dim; ++i)
            {
                M_A[row][i] = whitened[i] * inv_norm;
            }
            Scale_A[row] = norm;
        }
        else
        {
            memset(M_A[row], 0, sizeof(M_A[row]));
            Scale_A[row] = 0.0;
        }

        Lower[idx] = lower;
        Upper[idx] = upper;
        Enabled[idx] = isfinite(lower) || isfinite(upper);
        Is_Equality[idx] = isfinite(lower) && isfinite(upper) && lower == upper;

        // 若该行此前位于热启动活动集中，法向量变更后失效该项。
        Invalidate_Warm_Constraint(idx);
        return true;
    }

    /** @brief 仅更新第 row 条一般约束的上下界（O(1)，无需重算白化法向量）。 */
    bool Set_Constraint_Bounds(int row, float lower, float upper)
    {
        return Set_Constraint_Bounds_Double(row, (double) lower, (double) upper);
    }

    bool Set_Constraint_Bounds_Double(int row, double lower, double upper)
    {
        if (!Initialized || row < 0 || row >= Constraint_Dim || !Valid_Bound_Pair(lower, upper))
        {
            return false;
        }
        const int idx = Var_Dim + row;
        Lower[idx] = lower;
        Upper[idx] = upper;
        Enabled[idx] = isfinite(lower) || isfinite(upper);
        Is_Equality[idx] = isfinite(lower) && isfinite(upper) && lower == upper;
        return true;
    }

    bool Disable_Constraint(int row)
    {
        if (!Initialized || row < 0 || row >= Constraint_Dim)
        {
            return false;
        }
        const int idx = Var_Dim + row;
        Enabled[idx] = false;
        Is_Equality[idx] = false;
        Lower[idx] = -(double) INFINITY;
        Upper[idx] = (double) INFINITY;
        Invalidate_Warm_Constraint(idx);
        return true;
    }

    void Reset_Warm_Start()
    {
        Warm_Count = 0;
        Has_Warm_Start = false;
    }

    /** @brief 使用 float 线性梯度求解 QP；对最终发布的 float 输出同步执行原坐标硬约束认证。 @author zzm */
    bool Solve(const Vector &gradient)
    {
        double g_double[Var_Dim] = {};
        for (int i = 0; i < Var_Dim; ++i)
        {
            g_double[i] = (double) gradient.Data[i];
        }
        return Solve_Internal(g_double, true);
    }

    /** @brief 使用 double 线性梯度求解 QP；收敛到最优返回 true。 @author zzm */
    bool Solve_Double(const double *gradient)
    {
        return Solve_Internal(gradient, false);
    }

  private:
    bool Solve_Internal(const double *gradient, bool certify_float_output)
    {
        Iterations = 0;
        Refactorizations = 0;
        Last_Primal_Residual = 0.0;
        Last_Dual_Residual = 0.0;

        if (!Initialized)
        {
            Status = QP_NOT_INITIALIZED;
            Set_Fallback_Out();
            return false;
        }
        if (gradient == NULL)
        {
            Status = QP_INVALID_ARGUMENT;
            Set_Fallback_Out();
            return false;
        }
        for (int i = 0; i < Var_Dim; ++i)
        {
            if (!isfinite(gradient[i]))
            {
                Status = QP_INVALID_ARGUMENT;
                Set_Fallback_Out();
                return false;
            }
        }

        // 计算 v = R^{-T} g 及每条约束在白化空间中的归一化上下界。
        double v_vec[Var_Dim];
        Solve_R_Transpose(gradient, v_vec);
        for (int i = 0; i < Var_Dim; ++i)
        {
            if (!isfinite(v_vec[i]))
            {
                Status = QP_NUMERICAL_FAILURE;
                Set_Fallback_Out();
                return false;
            }
        }

        for (int i = 0; i < TOTAL_CONSTRAINTS; ++i)
        {
            Hat_Lower[i] = -(double) INFINITY;
            Hat_Upper[i] = (double) INFINITY;
            if (!Enabled[i])
            {
                continue;
            }
            const double scale = Constraint_Scale(i);
            if (scale == 0.0)
            {
                // 仅当原始法向量逐位全为零时才按零约束 0 in [Lower, Upper] 判定；若因白化下溢则报数值失败。
                if (i >= Var_Dim && !Is_Original_Row_Zero(i - Var_Dim))
                {
                    Status = QP_NUMERICAL_FAILURE;
                    Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                if ((isfinite(Lower[i]) && Lower[i] > Primal_Tol) ||
                    (isfinite(Upper[i]) && Upper[i] < -Primal_Tol))
                {
                    Status = QP_INFEASIBLE;
                    Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                continue;
            }
            const double shift = Dot_Row_Vector(i, v_vec);
            const double inv_scale = 1.0 / scale;
            if (isfinite(Lower[i]))
            {
                Hat_Lower[i] = Lower[i] * inv_scale + shift;
            }
            if (isfinite(Upper[i]))
            {
                Hat_Upper[i] = Upper[i] * inv_scale + shift;
            }
            if ((isfinite(Lower[i]) && !isfinite(Hat_Lower[i])) ||
                (isfinite(Upper[i]) && !isfinite(Hat_Upper[i])))
            {
                Status = QP_NUMERICAL_FAILURE;
                Set_Fallback_Out();
                return false;
            }
        }

        // 构建初始工作集：先装入全部独立等式约束，再装入合法的热启动活动约束。
        Clear_Working_Set();
        for (int i = 0; i < TOTAL_CONSTRAINTS; ++i)
        {
            if (!Enabled[i] || !Is_Equality[i] || Constraint_Scale(i) == 0.0)
            {
                continue;
            }
            double u_vec[Var_Dim] = {};
            double d_new = 0.0;
            Compute_Border(i, 1, u_vec, d_new);
            if (W_Count < Var_Dim && d_new > SINGULAR_TOL)
            {
                Append_Working(i, 1, u_vec, d_new, 0.0);
            }
            else
            {
                // 线性相关或近相关等式：在原始坐标区分可证明矛盾与数值秩亏。
                double alpha[Var_Dim] = {};
                Solve_L_Transpose(u_vec, alpha);
                const int dep_status = Check_Equality_Dependence(i, alpha);
                if (dep_status < 0)
                {
                    Status = QP_INFEASIBLE;
                    Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                if (dep_status == 0)
                {
                    Status = QP_NUMERICAL_FAILURE;
                    Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
            }
        }

        if (Warm_Start && Has_Warm_Start)
        {
            for (int w = 0; w < Warm_Count; ++w)
            {
                const int idx = Warm_Idx[w];
                const int8_t sense = Warm_Sense[w];
                if (idx < 0 || idx >= TOTAL_CONSTRAINTS || !Enabled[idx] ||
                    Is_Equality[idx] || Constraint_Scale(idx) == 0.0 || In_Working[idx])
                {
                    continue;
                }
                const double bound = sense > 0 ? Hat_Upper[idx] : -Hat_Lower[idx];
                if (!isfinite(bound))
                {
                    continue;
                }
                double u_vec[Var_Dim] = {};
                double d_new = 0.0;
                Compute_Border(idx, sense, u_vec, d_new);
                if (W_Count < Var_Dim && d_new > SINGULAR_TOL)
                {
                    Append_Working(idx, sense, u_vec, d_new, 0.0);
                }
            }
        }

        // 初始化对偶可行乘子：等式取精确解，不等式非负截断。
        if (W_Count > 0)
        {
            double mu_init[Var_Dim] = {};
            Solve_Working_Dual(mu_init);
            for (int j = 0; j < W_Count; ++j)
            {
                const int idx = W_Idx[j];
                Lambda[j] = Is_Equality[idx] ? mu_init[j] : fmax(0.0, mu_init[j]);
            }
        }

        bool bland_mode = false;
        bool refactorized_once = false;
        int zero_step_streak = 0;
        double w_vec[Var_Dim] = {};

        while (Iterations < Iteration_Limit)
        {
            ++Iterations;

            double mu[Var_Dim] = {};
            bool dual_feasible = true;
            if (W_Count > 0)
            {
                Solve_Working_Dual(mu);
                bool mu_finite = true;
                for (int j = 0; j < W_Count; ++j)
                {
                    if (!isfinite(mu[j]))
                    {
                        mu_finite = false;
                        break;
                    }
                }
                if (!mu_finite)
                {
                    if (!refactorized_once && Refactorize_Working())
                    {
                        refactorized_once = true;
                        Solve_Working_Dual(mu);
                        mu_finite = true;
                        for (int j = 0; j < W_Count; ++j)
                        {
                            if (!isfinite(mu[j]))
                            {
                                mu_finite = false;
                                break;
                            }
                        }
                    }
                    if (!mu_finite)
                    {
                        Status = QP_NUMERICAL_FAILURE;
                        Reset_Warm_Start();
                        Set_Fallback_Out();
                        return false;
                    }
                }
                for (int j = 0; j < W_Count; ++j)
                {
                    if (!Is_Equality[W_Idx[j]] && mu[j] < -Dual_Tol)
                    {
                        dual_feasible = false;
                        break;
                    }
                }
            }

            if (!dual_feasible)
            {
                // Case B：存在负的不等式乘子，沿 mu - Lambda 做最小比值回退并移除阻挡约束。
                double best_tau = 2.0;
                int drop_pos = -1;
                for (int j = 0; j < W_Count; ++j)
                {
                    if (Is_Equality[W_Idx[j]] || mu[j] >= -Dual_Tol)
                    {
                        continue;
                    }
                    const double denom = Lambda[j] - mu[j];
                    if (denom <= 0.0)
                    {
                        continue;
                    }
                    const double tau = fmax(0.0, Lambda[j] / denom);
                    if (drop_pos < 0 || tau < best_tau - 1.0e-12 ||
                        (fabs(tau - best_tau) <= 1.0e-12 &&
                         (bland_mode ? (W_Idx[j] < W_Idx[drop_pos]) : (mu[j] < mu[drop_pos]))))
                    {
                        best_tau = tau;
                        drop_pos = j;
                    }
                }
                if (drop_pos < 0)
                {
                    Status = QP_NUMERICAL_FAILURE;
                    Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                if (best_tau <= 1.0e-14)
                {
                    if (++zero_step_streak >= 6)
                    {
                        bland_mode = true;
                    }
                }
                else
                {
                    zero_step_streak = 0;
                }
                for (int j = 0; j < W_Count; ++j)
                {
                    Lambda[j] = Lambda[j] + best_tau * (mu[j] - Lambda[j]);
                    if (!Is_Equality[W_Idx[j]] && Lambda[j] < 0.0)
                    {
                        Lambda[j] = 0.0;
                    }
                }
                Remove_Working(drop_pos);
                continue;
            }

            // Case A：对偶可行，更新乘子与 w = -Q_W^T * Lambda（含病态活动集一步迭代精化），扫描违例的非活动约束。
            for (int j = 0; j < W_Count; ++j)
            {
                Lambda[j] = Is_Equality[W_Idx[j]] ? mu[j] : fmax(0.0, mu[j]);
            }
            Compute_W_Refined(w_vec);

            int add_idx = -1;
            int8_t add_sense = 0;
            double worst_viol = 0.0;
            for (int i = 0; i < TOTAL_CONSTRAINTS; ++i)
            {
                if (!Enabled[i] || In_Working[i] || Constraint_Scale(i) == 0.0)
                {
                    continue;
                }
                const double scale = Constraint_Scale(i);
                const double dot_val = Dot_Row_Vector(i, w_vec);
                const double viol_tol = fmax(1.0e-12, Primal_Tol / fmax(1.0, scale));

                if (isfinite(Hat_Upper[i]))
                {
                    const double viol = dot_val - Hat_Upper[i];
                    if (viol > viol_tol)
                    {
                        if (bland_mode)
                        {
                            add_idx = i;
                            add_sense = 1;
                            worst_viol = viol;
                            break;
                        }
                        if (viol > worst_viol)
                        {
                            worst_viol = viol;
                            add_idx = i;
                            add_sense = 1;
                        }
                    }
                }
                if (isfinite(Hat_Lower[i]))
                {
                    const double viol = Hat_Lower[i] - dot_val;
                    if (viol > viol_tol)
                    {
                        if (bland_mode)
                        {
                            add_idx = i;
                            add_sense = -1;
                            worst_viol = viol;
                            break;
                        }
                        if (viol > worst_viol)
                        {
                            worst_viol = viol;
                            add_idx = i;
                            add_sense = -1;
                        }
                    }
                }
            }

            if (add_idx < 0)
            {
                // 未发现违例约束：恢复原始解并在原坐标核查完整 KKT（原始、对偶符号、互补、平稳性）及单精度范围。
                double z_vec[Var_Dim] = {};
                Recover_Primal(w_vec, v_vec, z_vec);
                double p_res = 0.0;
                double d_res = 0.0;
                bool fits_float = true;
                for (int i = 0; i < Var_Dim; ++i)
                {
                    if (!Fits_Float(z_vec[i]))
                    {
                        fits_float = false;
                        break;
                    }
                }
                if (fits_float && Verify_KKT(z_vec, gradient, p_res, d_res))
                {
                    bool float_ok = true;
                    if (certify_float_output)
                    {
                        double z_float[Var_Dim] = {};
                        for (int i = 0; i < Var_Dim; ++i)
                        {
                            z_float[i] = (double) ((float) z_vec[i]);
                        }
                        double p_res_f = 0.0;
                        float_ok = Verify_Primal_Strict(z_float, p_res_f);
                        if (float_ok && p_res_f > p_res)
                        {
                            p_res = p_res_f;
                        }
                    }
                    if (float_ok)
                    {
                        Save_Warm_Start();
                        for (int i = 0; i < Var_Dim; ++i)
                        {
                            Out_Double[i] = z_vec[i];
                            Out.Data[i] = (float) z_vec[i];
                        }
                        Last_Primal_Residual = p_res;
                        Last_Dual_Residual = d_res;
                        Status = QP_OPTIMAL;
                        return true;
                    }
                }
                if (!refactorized_once && Refactorize_Working())
                {
                    refactorized_once = true;
                    continue;
                }
                Status = QP_NUMERICAL_FAILURE;
                Reset_Warm_Start();
                Set_Fallback_Out();
                return false;
            }

            // 尝试将 (add_idx, add_sense) 加入活动集。
            double u_vec[Var_Dim] = {};
            double d_new = 0.0;
            Compute_Border(add_idx, add_sense, u_vec, d_new);
            if (W_Count < Var_Dim && d_new > SINGULAR_TOL)
            {
                Append_Working(add_idx, add_sense, u_vec, d_new, 0.0);
                continue;
            }

            // 奇异/线性相关分支：求对偶零空间方向 Q_W^T * alpha = q_c。
            double alpha[Var_Dim] = {};
            Solve_L_Transpose(u_vec, alpha);
            double rep_err = 0.0;
            double b_dot_alpha = 0.0;
            Check_Representation(add_idx, add_sense, alpha, rep_err, b_dot_alpha);
            if (rep_err > 1.0e-5)
            {
                if (!refactorized_once && Refactorize_Working())
                {
                    refactorized_once = true;
                    continue;
                }
                Status = QP_NUMERICAL_FAILURE;
                Reset_Warm_Start();
                Set_Fallback_Out();
                return false;
            }

            // 寻找沿 Lambda_j - t * alpha_j 下降并触零的阻挡不等式。
            double best_t = (double) INFINITY;
            int drop_pos = -1;
            for (int j = 0; j < W_Count; ++j)
            {
                if (Is_Equality[W_Idx[j]] || alpha[j] <= DIR_TOL)
                {
                    continue;
                }
                const double t_val = fmax(0.0, Lambda[j] / alpha[j]);
                if (drop_pos < 0 || t_val < best_t - 1.0e-12 ||
                    (fabs(t_val - best_t) <= 1.0e-12 &&
                     (bland_mode ? (W_Idx[j] < W_Idx[drop_pos]) : (alpha[j] > alpha[drop_pos]))))
                {
                    best_t = t_val;
                    drop_pos = j;
                }
            }

            if (drop_pos < 0)
            {
                // 无阻挡不等式：仅当原始坐标精确平行射线或变量盒最坏下界严格证伪可行性时才报告 QP_INFEASIBLE。
                if (Certify_Farkas_Infeasible(add_idx, add_sense, alpha))
                {
                    Status = QP_INFEASIBLE;
                    Reset_Warm_Start();
                    Set_Fallback_Out();
                    return false;
                }
                if (!refactorized_once && Refactorize_Working())
                {
                    refactorized_once = true;
                    continue;
                }
                Status = QP_NUMERICAL_FAILURE;
                Reset_Warm_Start();
                Set_Fallback_Out();
                return false;
            }

            if (best_t <= 1.0e-14)
            {
                if (++zero_step_streak >= 6)
                {
                    bland_mode = true;
                }
            }
            else
            {
                zero_step_streak = 0;
            }

            for (int j = 0; j < W_Count; ++j)
            {
                Lambda[j] -= best_t * alpha[j];
                if (!Is_Equality[W_Idx[j]] && Lambda[j] < 0.0)
                {
                    Lambda[j] = 0.0;
                }
            }
            Remove_Working(drop_pos);

            // 移除阻挡行后再将新约束加入活动集。
            Compute_Border(add_idx, add_sense, u_vec, d_new);
            if (d_new <= SINGULAR_TOL && !refactorized_once && Refactorize_Working())
            {
                refactorized_once = true;
                Compute_Border(add_idx, add_sense, u_vec, d_new);
            }
            if (W_Count < Var_Dim && d_new > SINGULAR_TOL)
            {
                Append_Working(add_idx, add_sense, u_vec, d_new, best_t);
            }
            else
            {
                Status = QP_NUMERICAL_FAILURE;
                Reset_Warm_Start();
                Set_Fallback_Out();
                return false;
            }
        }

        Status = QP_MAX_ITERATIONS;
        Set_Fallback_Out();
        return false;
    }

    public:
    const Vector &Get_Out() const
    {
        return Out;
    }

    void Get_Out_Double(double *out) const
    {
        if (out == NULL)
        {
            return;
        }
        for (int i = 0; i < Var_Dim; ++i)
        {
            out[i] = Out_Double[i];
        }
    }

    Enum_QP_Status Get_Status() const
    {
        return Status;
    }

    uint32_t Get_Iterations() const
    {
        return Iterations;
    }

    bool Is_Converged() const
    {
        return Status == QP_OPTIMAL;
    }

    bool Is_Initialized() const
    {
        return Initialized;
    }

    uint32_t Get_Hessian_Factorizations() const
    {
        return Hessian_Factorizations;
    }

    uint32_t Get_Refactorizations() const
    {
        return Refactorizations;
    }

    double Get_Last_Primal_Residual() const
    {
        return Last_Primal_Residual;
    }

    double Get_Last_Dual_Residual() const
    {
        return Last_Dual_Residual;
    }

  private:
    static constexpr double SINGULAR_TOL = 1.0e-15;
    static constexpr double DIR_TOL = 1.0e-12;

    static bool Fits_Float(double x)
    {
        return isfinite(x) && fabs(x) <= (double) FLT_MAX;
    }

    static double Clamp_To_Float_Range(double x)
    {
        if (!isfinite(x))
        {
            return 0.0;
        }
        if (x > (double) FLT_MAX)
        {
            return (double) FLT_MAX;
        }
        if (x < -(double) FLT_MAX)
        {
            return -(double) FLT_MAX;
        }
        return x;
    }

    static int Upper_Tri_Index(int row, int col)
    {
        // 压缩上三角行主序：row <= col。
        return row * Var_Dim - (row * (row - 1)) / 2 + (col - row);
    }

    static bool Valid_Bound_Pair(double lower, double upper)
    {
        if (isnan(lower) || isnan(upper))
        {
            return false;
        }
        if (lower > upper)
        {
            return false;
        }
        if ((isinf(lower) && lower > 0.0) || (isinf(upper) && upper < 0.0))
        {
            return false;
        }
        return true;
    }

    static double Scaled_Norm(const double *vec, int len)
    {
        double max_abs = 0.0;
        for (int i = 0; i < len; ++i)
        {
            const double a = fabs(vec[i]);
            if (a > max_abs)
            {
                max_abs = a;
            }
        }
        if (max_abs == 0.0)
        {
            return 0.0;
        }
        double sum_sq = 0.0;
        for (int i = 0; i < len; ++i)
        {
            const double r = vec[i] / max_abs;
            sum_sq += r * r;
        }
        return max_abs * sqrt(sum_sq);
    }

    template <typename Scalar>
    bool Init_From_Row_Major(const Scalar *hessian_row_major, double *r_candidate,
                             uint32_t max_iterations, double primal_tolerance,
                             double dual_tolerance, bool warm_start)
    {
        if (hessian_row_major == NULL || r_candidate == NULL || max_iterations == 0 ||
            max_iterations > MAX_ITERATIONS_HARD_LIMIT ||
            !isfinite(primal_tolerance) || primal_tolerance <= 0.0 ||
            !isfinite(dual_tolerance) || dual_tolerance <= 0.0)
        {
            Status = Initialized ? Status : QP_INVALID_ARGUMENT;
            return false;
        }

        // 先在外部/临时三角缓冲区检验对称正定性，分解失败时保持原有配置完好。
        if (!Factorize_Hessian(hessian_row_major, r_candidate))
        {
            Status = Initialized ? Status : QP_NOT_POSITIVE_DEFINITE;
            return false;
        }

        memcpy(R_Factor, r_candidate, sizeof(R_Factor));
        Precompute_Simple_Whitening();

        for (int i = 0; i < Var_Dim; ++i)
        {
            Lower[i] = -(double) INFINITY;
            Upper[i] = (double) INFINITY;
            Enabled[i] = false;
            Is_Equality[i] = false;
            Out_Double[i] = 0.0;
            Out.Data[i] = 0.0f;
        }
        for (int r = 0; r < Constraint_Dim; ++r)
        {
            const int idx = Var_Dim + r;
            Lower[idx] = -(double) INFINITY;
            Upper[idx] = (double) INFINITY;
            Enabled[idx] = false;
            Is_Equality[idx] = false;
            Scale_A[r] = 0.0;
            memset(M_A[r], 0, sizeof(M_A[r]));
            memset(A_Original[r], 0, sizeof(A_Original[r]));
        }

        Iteration_Limit = max_iterations;
        Primal_Tol = primal_tolerance;
        Dual_Tol = dual_tolerance;
        Warm_Start = warm_start;
        Iterations = 0;
        Refactorizations = 0;
        ++Hessian_Factorizations;
        Last_Primal_Residual = 0.0;
        Last_Dual_Residual = 0.0;
        Initialized = true;
        Status = QP_NOT_INITIALIZED;
        Reset_Warm_Start();
        return true;
    }

    /** @brief 计算严格正定矩阵的压缩上三角 Cholesky 因子 H = R^T * R。 */
    template <typename Scalar>
    static bool Factorize_Hessian(const Scalar *h_row_major, double *r_out)
    {
        double max_diag = 0.0;
        for (int i = 0; i < Var_Dim; ++i)
        {
            const double d = (double) h_row_major[i * Var_Dim + i];
            if (!isfinite(d) || d <= 0.0)
            {
                return false;
            }
            max_diag = fmax(max_diag, d);
            for (int j = 0; j < i; ++j)
            {
                const double hij = (double) h_row_major[i * Var_Dim + j];
                const double hji = (double) h_row_major[j * Var_Dim + i];
                if (!isfinite(hij) || !isfinite(hji))
                {
                    return false;
                }
                const double sym_tol = 1.0e-6 * fmax(1.0, fmax(fabs(hij), fabs(hji)));
                if (fabs(hij - hji) > sym_tol)
                {
                    return false;
                }
            }
        }

        const double pivot_floor = 1.0e-13 * max_diag;
        for (int i = 0; i < Var_Dim; ++i)
        {
            for (int j = i; j < Var_Dim; ++j)
            {
                double sum = 0.5 * ((double) h_row_major[i * Var_Dim + j] +
                                    (double) h_row_major[j * Var_Dim + i]);
                for (int k = 0; k < i; ++k)
                {
                    sum -= r_out[Upper_Tri_Index(k, i)] * r_out[Upper_Tri_Index(k, j)];
                }
                if (i == j)
                {
                    if (!isfinite(sum) || sum <= pivot_floor)
                    {
                        return false;
                    }
                    r_out[Upper_Tri_Index(i, i)] = sqrt(sum);
                }
                else
                {
                    const double val = sum / r_out[Upper_Tri_Index(i, i)];
                    if (!isfinite(val))
                    {
                        return false;
                    }
                    r_out[Upper_Tri_Index(i, j)] = val;
                }
            }
        }
        return true;
    }

    /** @brief 解下三角方程 R^T * y = rhs。 */
    void Solve_R_Transpose(const double *rhs, double *y) const
    {
        for (int i = 0; i < Var_Dim; ++i)
        {
            double sum = rhs[i];
            for (int k = 0; k < i; ++k)
            {
                sum -= R_Factor[Upper_Tri_Index(k, i)] * y[k];
            }
            y[i] = sum / R_Factor[Upper_Tri_Index(i, i)];
        }
    }

    /** @brief 解上三角方程 R * x = rhs。 */
    void Solve_R(const double *rhs, double *x) const
    {
        for (int i = Var_Dim - 1; i >= 0; --i)
        {
            double sum = rhs[i];
            for (int k = i + 1; k < Var_Dim; ++k)
            {
                sum -= R_Factor[Upper_Tri_Index(i, k)] * x[k];
            }
            x[i] = sum / R_Factor[Upper_Tri_Index(i, i)];
        }
    }

    /** @brief 预计算简单变量界对应的单位范数白化行 m_i = R^{-T} e_i / ||R^{-T} e_i||。 */
    void Precompute_Simple_Whitening()
    {
        for (int i = 0; i < Var_Dim; ++i)
        {
            double col[Var_Dim];
            for (int k = 0; k < i; ++k)
            {
                col[k] = 0.0;
            }
            col[i] = 1.0 / R_Factor[Upper_Tri_Index(i, i)];
            for (int row = i + 1; row < Var_Dim; ++row)
            {
                double sum = 0.0;
                for (int k = i; k < row; ++k)
                {
                    sum -= R_Factor[Upper_Tri_Index(k, row)] * col[k];
                }
                col[row] = sum / R_Factor[Upper_Tri_Index(row, row)];
            }
            const double norm = Scaled_Norm(col, Var_Dim);
            Simple_Scale[i] = norm;
            const double inv_norm = 1.0 / norm;
            for (int k = i; k < Var_Dim; ++k)
            {
                Simple_M[Upper_Tri_Index(i, k)] = col[k] * inv_norm;
            }
        }
    }

    double Constraint_Scale(int idx) const
    {
        return idx < Var_Dim ? Simple_Scale[idx] : Scale_A[idx - Var_Dim];
    }

    void Copy_Signed_Row(int idx, int8_t sense, double *out) const
    {
        const double s = sense > 0 ? 1.0 : -1.0;
        if (idx < Var_Dim)
        {
            for (int k = 0; k < idx; ++k)
            {
                out[k] = 0.0;
            }
            for (int k = idx; k < Var_Dim; ++k)
            {
                out[k] = s * Simple_M[Upper_Tri_Index(idx, k)];
            }
        }
        else
        {
            const int row = idx - Var_Dim;
            for (int k = 0; k < Var_Dim; ++k)
            {
                out[k] = s * M_A[row][k];
            }
        }
    }

    double Dot_Row_Vector(int idx, const double *vec) const
    {
        double sum = 0.0;
        if (idx < Var_Dim)
        {
            for (int k = idx; k < Var_Dim; ++k)
            {
                sum += Simple_M[Upper_Tri_Index(idx, k)] * vec[k];
            }
        }
        else
        {
            const int row = idx - Var_Dim;
            for (int k = 0; k < Var_Dim; ++k)
            {
                sum += M_A[row][k] * vec[k];
            }
        }
        return sum;
    }

    void Clear_Working_Set()
    {
        W_Count = 0;
        memset(In_Working, 0, sizeof(In_Working));
    }

    /** @brief 计算候选约束相对当前活动集的 LDLᵀ 边框向量 u 与 Schur 补主元 d_new。 */
    void Compute_Border(int idx, int8_t sense, double *u_out, double &d_new) const
    {
        double q_c[Var_Dim];
        Copy_Signed_Row(idx, sense, q_c);

        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        double y[Var_Dim] = {};
        double dot_sum = 0.0;
        for (int j = 0; j < count; ++j)
        {
            double r_j = 0.0;
            for (int k = 0; k < Var_Dim; ++k)
            {
                r_j += Q_W[j][k] * q_c[k];
            }
            double sum = r_j;
            for (int p = 0; p < j; ++p)
            {
                sum -= L_W[j][p] * y[p];
            }
            y[j] = sum;
            u_out[j] = sum / D_W[j];
            dot_sum += sum * u_out[j];
        }
        d_new = 1.0 - dot_sum;
        // 近线性相关时直接计算正交残差 ||q_c - Q_W^T alpha||_2^2，避免 1 - dot_sum 大数消减。
        if (count > 0 && d_new < 1.0e-4)
        {
            double alpha[Var_Dim] = {};
            Solve_L_Transpose(u_out, alpha);
            double orth_sq = 0.0;
            for (int k = 0; k < Var_Dim; ++k)
            {
                double recon = 0.0;
                for (int j = 0; j < count; ++j)
                {
                    recon += Q_W[j][k] * alpha[j];
                }
                const double rk = q_c[k] - recon;
                orth_sq += rk * rk;
            }
            d_new = orth_sq;
        }
    }

    void Append_Working(int idx, int8_t sense, const double *u_vec, double d_new, double lambda_init)
    {
        const int pos = W_Count;
        if (pos < 0 || pos >= Var_Dim)
        {
            return;
        }
        W_Idx[pos] = idx;
        W_Sense[pos] = sense;
        In_Working[idx] = true;
        Copy_Signed_Row(idx, sense, Q_W[pos]);
        for (int j = 0; j < pos; ++j)
        {
            L_W[pos][j] = u_vec[j];
        }
        L_W[pos][pos] = 1.0;
        D_W[pos] = d_new;
        Lambda[pos] = lambda_init;
        W_Count = pos + 1;
    }

    /** @brief 移除活动集第 pos 行并对尾部 LDLᵀ 因子执行无条件稳定的正秩一更新（Arnström Lemma 4）。 */
    void Remove_Working(int pos)
    {
        const int old_k = W_Count < Var_Dim ? W_Count : Var_Dim;
        if (pos < 0 || pos >= old_k)
        {
            return;
        }
        const int removed_idx = W_Idx[pos];
        In_Working[removed_idx] = false;

        double alpha = D_W[pos];
        double v_col[Var_Dim] = {};
        for (int i = pos + 1; i < old_k; ++i)
        {
            v_col[i] = L_W[i][pos];
        }

        // 先将左侧列 [0..pos-1] 及行元数据上移一格。
        for (int i = pos + 1; i < old_k; ++i)
        {
            W_Idx[i - 1] = W_Idx[i];
            W_Sense[i - 1] = W_Sense[i];
            Lambda[i - 1] = Lambda[i];
            memcpy(Q_W[i - 1], Q_W[i], sizeof(Q_W[i]));
            for (int c = 0; c < pos; ++c)
            {
                L_W[i - 1][c] = L_W[i][c];
            }
        }

        // 对尾部子矩阵执行正秩一更新：L_33 D_3 L_33^T + alpha * v * v^T。
        for (int i = pos + 1; i < old_k; ++i)
        {
            const double v_i = v_col[i];
            const double d_old = D_W[i];
            const double d_new = d_old + alpha * v_i * v_i;
            const double beta = (alpha * v_i) / d_new;
            alpha = (alpha * d_old) / d_new;
            D_W[i - 1] = d_new;
            L_W[i - 1][i - 1] = 1.0;
            for (int j = i + 1; j < old_k; ++j)
            {
                const double l_ji = L_W[j][i];
                v_col[j] -= v_i * l_ji;
                L_W[j - 1][i - 1] = l_ji + beta * v_col[j];
            }
        }
        W_Count = old_k - 1;
    }

    /** @brief 从当前活动集原行重新计算 LDLᵀ，消除极端条件数下的累积漂移。 */
    bool Refactorize_Working()
    {
        ++Refactorizations;
        const int saved_k = W_Count < Var_Dim ? W_Count : Var_Dim;
        int saved_idx[Var_Dim] = {};
        int8_t saved_sense[Var_Dim] = {};
        double saved_lambda[Var_Dim] = {};
        for (int j = 0; j < saved_k; ++j)
        {
            saved_idx[j] = W_Idx[j];
            saved_sense[j] = W_Sense[j];
            saved_lambda[j] = Lambda[j];
        }
        Clear_Working_Set();
        for (int j = 0; j < saved_k; ++j)
        {
            double u_vec[Var_Dim] = {};
            double d_new = 0.0;
            Compute_Border(saved_idx[j], saved_sense[j], u_vec, d_new);
            if (d_new <= SINGULAR_TOL)
            {
                return false;
            }
            Append_Working(saved_idx[j], saved_sense[j], u_vec, d_new, saved_lambda[j]);
        }
        return true;
    }

    void Solve_LDL_System(const double *rhs, double *out) const
    {
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        double y[Var_Dim] = {};
        for (int i = 0; i < count; ++i)
        {
            double sum = rhs[i];
            for (int j = 0; j < i; ++j)
            {
                sum -= L_W[i][j] * y[j];
            }
            y[i] = sum;
        }
        for (int i = count - 1; i >= 0; --i)
        {
            double sum = y[i] / D_W[i];
            for (int j = i + 1; j < count; ++j)
            {
                sum -= L_W[j][i] * out[j];
            }
            out[i] = sum;
        }
    }

    void Solve_Working_Dual(double *mu) const
    {
        // 解 L * D * L^T * mu = -b_W。
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        double rhs[Var_Dim] = {};
        for (int i = 0; i < count; ++i)
        {
            const int idx = W_Idx[i];
            const double b_i = W_Sense[i] > 0 ? Hat_Upper[idx] : -Hat_Lower[idx];
            rhs[i] = -b_i;
        }
        Solve_LDL_System(rhs, mu);
    }

    void Solve_L_Transpose(const double *rhs, double *out) const
    {
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        for (int i = count - 1; i >= 0; --i)
        {
            double sum = rhs[i];
            for (int j = i + 1; j < count; ++j)
            {
                sum -= L_W[j][i] * out[j];
            }
            out[i] = sum;
        }
    }

    void Multiply_R(const double *z_vec, double *rz_out) const
    {
        for (int i = 0; i < Var_Dim; ++i)
        {
            double sum = 0.0;
            for (int j = i; j < Var_Dim; ++j)
            {
                sum += R_Factor[Upper_Tri_Index(i, j)] * z_vec[j];
            }
            rz_out[i] = sum;
        }
    }

    void Multiply_R_Transpose(const double *x_vec, double *out) const
    {
        for (int j = 0; j < Var_Dim; ++j)
        {
            double sum = 0.0;
            for (int i = 0; i <= j; ++i)
            {
                sum += R_Factor[Upper_Tri_Index(i, j)] * x_vec[i];
            }
            out[j] = sum;
        }
    }

    static double Gamma_Bound(int n_terms)
    {
        const double nu = (double) n_terms * DBL_EPSILON;
        return nu / (1.0 - nu);
    }

    bool Is_Original_Row_Zero(int row) const
    {
        for (int k = 0; k < Var_Dim; ++k)
        {
            if (A_Original[row][k] != 0.0)
            {
                return false;
            }
        }
        return true;
    }

    /** @brief 复制原始坐标系下的带符号约束行（a^T z <= b 形式）。 */
    void Copy_Original_Signed_Row(int idx, int8_t sense, double *out) const
    {
        if (idx < Var_Dim)
        {
            memset(out, 0, sizeof(double) * (size_t) Var_Dim);
            out[idx] = sense > 0 ? 1.0 : -1.0;
            return;
        }
        const int row = idx - Var_Dim;
        if (sense > 0)
        {
            for (int k = 0; k < Var_Dim; ++k)
            {
                out[k] = A_Original[row][k];
            }
        }
        else
        {
            for (int k = 0; k < Var_Dim; ++k)
            {
                out[k] = -A_Original[row][k];
            }
        }
    }

    /** @brief 在原始坐标系计算 r_orig^T z 在变量盒上的严格区间及舍入误差界（无白化误差传播）。 */
    void Compute_Original_Box_Bounds(const double *r_orig, const double *r_err,
                                     double &l_box, double &u_box, double &abs_scale,
                                     double &err_bound) const
    {
        l_box = 0.0;
        u_box = 0.0;
        abs_scale = 0.0;
        err_bound = 0.0;
        for (int k = 0; k < Var_Dim; ++k)
        {
            const double rk = r_orig[k];
            const double ek = r_err[k];
            const double lo_k = Enabled[k] ? Lower[k] : -(double) INFINITY;
            const double hi_k = Enabled[k] ? Upper[k] : (double) INFINITY;
            if (ek > 0.0)
            {
                if (isfinite(lo_k) && isfinite(hi_k))
                {
                    err_bound += ek * fmax(fabs(lo_k), fabs(hi_k));
                }
                else
                {
                    // 无界方向上存在非零舍入不确定度：保守取消盒区间证明。
                    l_box = -(double) INFINITY;
                    u_box = (double) INFINITY;
                    continue;
                }
            }
            if (rk == 0.0)
            {
                continue;
            }
            if (rk > 0.0)
            {
                if (isfinite(lo_k) && isfinite(l_box))
                {
                    l_box += rk * lo_k;
                    abs_scale += fabs(rk * lo_k);
                }
                else
                {
                    l_box = -(double) INFINITY;
                }
                if (isfinite(hi_k) && isfinite(u_box))
                {
                    u_box += rk * hi_k;
                    abs_scale += fabs(rk * hi_k);
                }
                else
                {
                    u_box = (double) INFINITY;
                }
            }
            else
            {
                if (isfinite(hi_k) && isfinite(l_box))
                {
                    l_box += rk * hi_k;
                    abs_scale += fabs(rk * hi_k);
                }
                else
                {
                    l_box = -(double) INFINITY;
                }
                if (isfinite(lo_k) && isfinite(u_box))
                {
                    u_box += rk * lo_k;
                    abs_scale += fabs(rk * lo_k);
                }
                else
                {
                    u_box = (double) INFINITY;
                }
            }
        }
    }

    /** @brief 在原始坐标系检查候选约束与活动行是否逐位精确共线：a_c[k] == ratio * a_j[k]。 */
    bool Match_Exact_Original_Parallel_Row(int cand_idx, int8_t cand_sense,
                                           int &match_j, double &ratio_out) const
    {
        double a_c[Var_Dim] = {};
        Copy_Original_Signed_Row(cand_idx, cand_sense, a_c);
        int pivot = -1;
        double max_abs = 0.0;
        for (int k = 0; k < Var_Dim; ++k)
        {
            const double ak = fabs(a_c[k]);
            if (ak > max_abs)
            {
                max_abs = ak;
                pivot = k;
            }
        }
        if (pivot < 0 || max_abs == 0.0)
        {
            return false;
        }

        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        double a_j[Var_Dim] = {};
        for (int j = 0; j < count; ++j)
        {
            Copy_Original_Signed_Row(W_Idx[j], W_Sense[j], a_j);
            if (a_j[pivot] == 0.0)
            {
                continue;
            }
            const double ratio = a_c[pivot] / a_j[pivot];
            if (!isfinite(ratio) || ratio == 0.0)
            {
                continue;
            }
            // 仅允许精确二次幂比例（纯指数位移无尾数舍入），并排除次正规下溢，杜绝如 3*fl(1/3)==1 的伪共线。
            int exponent = 0;
            if (frexp(fabs(ratio), &exponent) != 0.5)
            {
                continue;
            }
            bool exact = true;
            for (int k = 0; k < Var_Dim; ++k)
            {
                if (a_c[k] != ratio * a_j[k] ||
                    (a_j[k] != 0.0 && (fabs(a_c[k]) < DBL_MIN || fabs(a_j[k]) < DBL_MIN)))
                {
                    exact = false;
                    break;
                }
            }
            if (exact)
            {
                match_j = j;
                ratio_out = ratio;
                return true;
            }
        }
        return false;
    }

    /** @brief 在原始坐标系核查线性相关等式约束：-1 确认不可行，0 数值秩亏，+1 精确冗余一致。 */
    int Check_Equality_Dependence(int idx, const double *alpha) const
    {
        const double b_c = Upper[idx];

        // 情形 1：原始法向量逐位精确共线 a_c == ratio * a_j（无白化精度损失）。
        int match_j = -1;
        double ratio = 0.0;
        if (Match_Exact_Original_Parallel_Row(idx, 1, match_j, ratio))
        {
            const int w_i = W_Idx[match_j];
            const double b_j = W_Sense[match_j] > 0 ? Upper[w_i] : -Lower[w_i];
            const double scaled_bj = ratio * b_j;
            if (!isfinite(scaled_bj))
            {
                return 0;
            }
            const double delta_exact = b_c - scaled_bj;
            const double rhs_err = 16.0 * DBL_EPSILON * (fabs(b_c) + fabs(scaled_bj));
            const double eq_tol = fmax(Primal_Tol, 1.0e-7) + rhs_err;
            if (fabs(delta_exact) > eq_tol)
            {
                return -1;
            }
            return 1;
        }

        // 情形 2：映射回原始乘子并在原始坐标计算线性组合残差与变量盒严格区间。
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        const double scale_c = Constraint_Scale(idx);
        if (scale_c <= 0.0)
        {
            return 0;
        }
        const double y_c = 1.0 / scale_c;
        double y_orig[Var_Dim] = {};
        double delta_orig = y_c * b_c;
        double rhs_abs = fabs(y_c * b_c);
        for (int j = 0; j < count; ++j)
        {
            const int w_i = W_Idx[j];
            const double s_j = Constraint_Scale(w_i);
            if (s_j <= 0.0)
            {
                return 0;
            }
            const double y_j = -alpha[j] / s_j;
            if (!isfinite(y_j))
            {
                return 0;
            }
            y_orig[j] = y_j;
            const double b_j = W_Sense[j] > 0 ? Upper[w_i] : -Lower[w_i];
            const double term = y_j * b_j;
            delta_orig += term;
            rhs_abs += fabs(term);
        }

        double a_c[Var_Dim] = {};
        Copy_Original_Signed_Row(idx, 1, a_c);
        double r_orig[Var_Dim] = {};
        double r_abs[Var_Dim] = {};
        for (int k = 0; k < Var_Dim; ++k)
        {
            const double term = y_c * a_c[k];
            r_orig[k] = term;
            r_abs[k] = fabs(term);
        }
        double a_j[Var_Dim] = {};
        for (int j = 0; j < count; ++j)
        {
            Copy_Original_Signed_Row(W_Idx[j], W_Sense[j], a_j);
            const double y_j = y_orig[j];
            for (int k = 0; k < Var_Dim; ++k)
            {
                const double term = y_j * a_j[k];
                r_orig[k] += term;
                r_abs[k] += fabs(term);
            }
        }

        const double gamma_k = Gamma_Bound(count + 2);
        double r_err[Var_Dim] = {};
        for (int k = 0; k < Var_Dim; ++k)
        {
            r_err[k] = gamma_k * r_abs[k];
        }
        const double e_delta = gamma_k * rhs_abs;
        if (!isfinite(delta_orig) || !isfinite(e_delta))
        {
            return 0;
        }

        double l_box = -(double) INFINITY;
        double u_box = (double) INFINITY;
        double box_scale = 0.0;
        double box_err = 0.0;
        Compute_Original_Box_Bounds(r_orig, r_err, l_box, u_box, box_scale, box_err);
        const double margin = fmax(Primal_Tol, 1.0e-7) * y_c + e_delta + box_err;

        if ((isfinite(l_box) && delta_orig < l_box - margin) ||
            (isfinite(u_box) && delta_orig > u_box + margin))
        {
            return -1;
        }
        if (isfinite(l_box) && isfinite(u_box) &&
            Scaled_Norm(r_orig, Var_Dim) <= 1.0e-14 * y_c &&
            fabs(delta_orig) <= margin)
        {
            return 1;
        }
        return 0;
    }

    /** @brief 在原始坐标系用精确平行射线或变量盒最坏下界严格认证 Farkas 不可行性。 */
    bool Certify_Farkas_Infeasible(int add_idx, int8_t add_sense, const double *alpha) const
    {
        const double b_c = add_sense > 0 ? Upper[add_idx] : -Lower[add_idx];

        // 情形 1：原始法向量逐位精确共线且符号满足 Farkas 乘子合法性（等式任意号，不等式须反向）。
        int match_j = -1;
        double ratio = 0.0;
        if (Match_Exact_Original_Parallel_Row(add_idx, add_sense, match_j, ratio))
        {
            const int w_i = W_Idx[match_j];
            if (Is_Equality[w_i] || ratio < 0.0)
            {
                const double b_j = W_Sense[match_j] > 0 ? Upper[w_i] : -Lower[w_i];
                const double scaled_bj = ratio * b_j;
                if (isfinite(scaled_bj))
                {
                    const double delta_exact = b_c - scaled_bj;
                    const double rhs_err = 16.0 * DBL_EPSILON * (fabs(b_c) + fabs(scaled_bj));
                    const double margin = fmax(1.0e-9, Primal_Tol) + rhs_err;
                    return delta_exact < -margin;
                }
            }
        }

        // 情形 2：映射回原始非负 Farkas 乘子并在原始变量盒上严格验证 r_orig^T z >= l_box > delta_orig。
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        const double scale_c = Constraint_Scale(add_idx);
        if (scale_c <= 0.0)
        {
            return false;
        }
        const double y_c = 1.0 / scale_c;
        double y_orig[Var_Dim] = {};
        double delta_orig = y_c * b_c;
        double rhs_abs = fabs(y_c * b_c);
        for (int j = 0; j < count; ++j)
        {
            const int w_i = W_Idx[j];
            const double s_j = Constraint_Scale(w_i);
            if (s_j <= 0.0)
            {
                return false;
            }
            const double y_white = Is_Equality[w_i] ? -alpha[j] : fmax(0.0, -alpha[j]);
            const double y_j = y_white / s_j;
            if (!isfinite(y_j))
            {
                return false;
            }
            y_orig[j] = y_j;
            const double b_j = W_Sense[j] > 0 ? Upper[w_i] : -Lower[w_i];
            const double term = y_j * b_j;
            delta_orig += term;
            rhs_abs += fabs(term);
        }

        double a_c[Var_Dim] = {};
        Copy_Original_Signed_Row(add_idx, add_sense, a_c);
        double r_orig[Var_Dim] = {};
        double r_abs[Var_Dim] = {};
        for (int k = 0; k < Var_Dim; ++k)
        {
            const double term = y_c * a_c[k];
            r_orig[k] = term;
            r_abs[k] = fabs(term);
        }
        double a_j[Var_Dim] = {};
        for (int j = 0; j < count; ++j)
        {
            Copy_Original_Signed_Row(W_Idx[j], W_Sense[j], a_j);
            const double y_j = y_orig[j];
            for (int k = 0; k < Var_Dim; ++k)
            {
                const double term = y_j * a_j[k];
                r_orig[k] += term;
                r_abs[k] += fabs(term);
            }
        }

        const double gamma_k = Gamma_Bound(count + 2);
        double r_err[Var_Dim] = {};
        for (int k = 0; k < Var_Dim; ++k)
        {
            r_err[k] = gamma_k * r_abs[k];
        }
        const double e_delta = gamma_k * rhs_abs;
        if (!isfinite(delta_orig) || !isfinite(e_delta))
        {
            return false;
        }

        double l_box = -(double) INFINITY;
        double u_box = (double) INFINITY;
        double box_scale = 0.0;
        double box_err = 0.0;
        Compute_Original_Box_Bounds(r_orig, r_err, l_box, u_box, box_scale, box_err);
        if (isfinite(l_box))
        {
            const double margin = fmax(1.0e-9, Primal_Tol * y_c) + e_delta + box_err;
            return delta_orig < l_box - margin;
        }
        return false;
    }

    void Check_Representation(int idx, int8_t sense, const double *alpha,
                              double &max_err, double &b_dot_alpha) const
    {
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        double q_c[Var_Dim] = {};
        Copy_Signed_Row(idx, sense, q_c);
        max_err = 0.0;
        for (int k = 0; k < Var_Dim; ++k)
        {
            double recon = 0.0;
            for (int j = 0; j < count; ++j)
            {
                recon += Q_W[j][k] * alpha[j];
            }
            max_err = fmax(max_err, fabs(recon - q_c[k]));
        }
        b_dot_alpha = 0.0;
        for (int j = 0; j < count; ++j)
        {
            const int w_i = W_Idx[j];
            const double b_j = W_Sense[j] > 0 ? Hat_Upper[w_i] : -Hat_Lower[w_i];
            b_dot_alpha += b_j * alpha[j];
        }
    }

    void Compute_W_Refined(double *w_out)
    {
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        for (int k = 0; k < Var_Dim; ++k)
        {
            double sum = 0.0;
            for (int j = 0; j < count; ++j)
            {
                sum -= Q_W[j][k] * Lambda[j];
            }
            w_out[k] = sum;
        }
        if (count == 0)
        {
            return;
        }

        // 病态活动集下对 Q_W w = b_W 做一步残差迭代精化，避免大乘子相消损失 w 的精度。
        double r_b[Var_Dim] = {};
        double max_res = 0.0;
        for (int j = 0; j < count; ++j)
        {
            const int idx = W_Idx[j];
            const double b_j = W_Sense[j] > 0 ? Hat_Upper[idx] : -Hat_Lower[idx];
            double qw = 0.0;
            for (int k = 0; k < Var_Dim; ++k)
            {
                qw += Q_W[j][k] * w_out[k];
            }
            r_b[j] = qw - b_j;
            max_res = fmax(max_res, fabs(r_b[j]));
        }
        if (max_res <= 1.0e-12)
        {
            return;
        }

        double d_mu[Var_Dim] = {};
        Solve_LDL_System(r_b, d_mu);
        for (int j = 0; j < count; ++j)
        {
            if (!isfinite(d_mu[j]))
            {
                return;
            }
            if (!Is_Equality[W_Idx[j]] && (Lambda[j] + d_mu[j]) < -10.0 * Dual_Tol)
            {
                return;
            }
        }
        double w_cand[Var_Dim] = {};
        for (int k = 0; k < Var_Dim; ++k)
        {
            double corr = 0.0;
            for (int j = 0; j < count; ++j)
            {
                corr += Q_W[j][k] * d_mu[j];
            }
            w_cand[k] = w_out[k] - corr;
        }
        double cand_res = 0.0;
        for (int j = 0; j < count; ++j)
        {
            const int idx = W_Idx[j];
            const double b_j = W_Sense[j] > 0 ? Hat_Upper[idx] : -Hat_Lower[idx];
            double qw = 0.0;
            for (int k = 0; k < Var_Dim; ++k)
            {
                qw += Q_W[j][k] * w_cand[k];
            }
            cand_res = fmax(cand_res, fabs(qw - b_j));
        }
        if (isfinite(cand_res) && cand_res < max_res)
        {
            for (int k = 0; k < Var_Dim; ++k)
            {
                w_out[k] = w_cand[k];
            }
            for (int j = 0; j < count; ++j)
            {
                Lambda[j] += d_mu[j];
                if (!Is_Equality[W_Idx[j]] && Lambda[j] < 0.0)
                {
                    Lambda[j] = 0.0;
                }
            }
        }
    }

    void Recover_Primal(const double *w_vec, const double *v_vec, double *z_out) const
    {
        double diff[Var_Dim] = {};
        for (int i = 0; i < Var_Dim; ++i)
        {
            diff[i] = w_vec[i] - v_vec[i];
        }
        Solve_R(diff, z_out);
    }

    /** @brief 直接使用原始约束矩阵 A_Original 求值 v_i = sum A_ij z_j 与 Higham gamma_n 严格误差界。 */
    bool Eval_Original_Constraint(int idx, const double *z_vec, double &val, double &eval_err) const
    {
        if (idx < Var_Dim)
        {
            val = z_vec[idx];
            eval_err = 0.0;
            return isfinite(val);
        }
        const int row = idx - Var_Dim;
        double dot_val = 0.0;
        double abs_dot = 0.0;
        for (int k = 0; k < Var_Dim; ++k)
        {
            const double prod = A_Original[row][k] * z_vec[k];
            dot_val += prod;
            abs_dot += fabs(prod);
        }
        val = dot_val;
        eval_err = Gamma_Bound(Var_Dim) * abs_dot;
        return isfinite(val) && isfinite(eval_err);
    }

    /** @brief 严格原坐标原始可行性检查：直接使用 A_Original 与 Higham gamma_n 误差界向严格侧加严。 */
    bool Verify_Primal_Strict(const double *z_vec, double &primal_res) const
    {
        for (int i = 0; i < Var_Dim; ++i)
        {
            if (!isfinite(z_vec[i]))
            {
                return false;
            }
        }
        const double strict_tol = 2.0 * Primal_Tol;
        primal_res = 0.0;
        for (int i = 0; i < TOTAL_CONSTRAINTS; ++i)
        {
            if (!Enabled[i])
            {
                continue;
            }
            double val = 0.0;
            double eval_err = 0.0;
            if (!Eval_Original_Constraint(i, z_vec, val, eval_err))
            {
                return false;
            }
            if (isfinite(Upper[i]))
            {
                const double viol = val - Upper[i];
                if (viol > primal_res)
                {
                    primal_res = viol;
                }
                if (viol + eval_err > strict_tol)
                {
                    return false;
                }
            }
            if (isfinite(Lower[i]))
            {
                const double viol = Lower[i] - val;
                if (viol > primal_res)
                {
                    primal_res = viol;
                }
                if (viol + eval_err > strict_tol)
                {
                    return false;
                }
            }
        }
        return isfinite(primal_res);
    }

    /** @brief 原坐标完整 KKT 核查：基于 A_Original 的严格原始可行性、乘子符号、互补松弛与梯度平稳性。 */
    bool Verify_KKT(const double *z_vec, const double *gradient,
                    double &primal_res, double &dual_res) const
    {
        if (!Verify_Primal_Strict(z_vec, primal_res))
        {
            return false;
        }

        const double strict_tol = 2.0 * Primal_Tol;

        // 2. 对偶可行性（不等式乘子非负）与基于 A_Original 的原坐标互补松弛检查。
        const int count = W_Count < Var_Dim ? W_Count : Var_Dim;
        double comp_res = 0.0;
        for (int j = 0; j < count; ++j)
        {
            const int idx = W_Idx[j];
            if (!isfinite(Lambda[j]))
            {
                return false;
            }
            if (!Is_Equality[idx] && Lambda[j] < -10.0 * Dual_Tol)
            {
                return false;
            }
            double val = 0.0;
            double eval_err = 0.0;
            if (!Eval_Original_Constraint(idx, z_vec, val, eval_err))
            {
                return false;
            }
            const double bound = W_Sense[j] > 0 ? Upper[idx] : Lower[idx];
            if (!isfinite(bound))
            {
                return false;
            }
            const double gap = fabs(val - bound);
            if (Is_Equality[idx] || Lambda[j] > Dual_Tol)
            {
                if (gap > comp_res)
                {
                    comp_res = gap;
                }
                if (gap + eval_err > strict_tol)
                {
                    return false;
                }
            }
        }

        // 3. 原坐标梯度平稳性检查：H z + g + sum_j (Lambda_j / s_j) * a_orig_j = 0。
        double rz[Var_Dim] = {};
        Multiply_R(z_vec, rz);
        double hz[Var_Dim] = {};
        Multiply_R_Transpose(rz, hz);
        double at_lam[Var_Dim] = {};
        double at_lam_abs[Var_Dim] = {};
        double a_j[Var_Dim] = {};
        for (int j = 0; j < count; ++j)
        {
            const int idx = W_Idx[j];
            const double s_j = Constraint_Scale(idx);
            if (s_j <= 0.0)
            {
                return false;
            }
            const double lam_orig = Lambda[j] / s_j;
            if (!isfinite(lam_orig))
            {
                return false;
            }
            Copy_Original_Signed_Row(idx, W_Sense[j], a_j);
            for (int i = 0; i < Var_Dim; ++i)
            {
                const double term = lam_orig * a_j[i];
                at_lam[i] += term;
                at_lam_abs[i] += fabs(term);
            }
        }
        double stat_res = 0.0;
        for (int i = 0; i < Var_Dim; ++i)
        {
            const double r_i = fabs(hz[i] + gradient[i] + at_lam[i]);
            if (!isfinite(r_i))
            {
                return false;
            }
            if (r_i > stat_res)
            {
                stat_res = r_i;
            }
            const double comp_scale = 1.0 + fabs(hz[i]) + fabs(gradient[i]) + at_lam_abs[i];
            const double stat_tol = fmax(1.0e-6, 1.0e-8 * comp_scale);
            if (r_i > stat_tol)
            {
                return false;
            }
        }

        dual_res = fmax(stat_res, comp_res);
        return isfinite(primal_res) && isfinite(dual_res);
    }

    void Save_Warm_Start()
    {
        Warm_Count = W_Count;
        for (int j = 0; j < W_Count; ++j)
        {
            Warm_Idx[j] = W_Idx[j];
            Warm_Sense[j] = W_Sense[j];
        }
        Has_Warm_Start = true;
    }

    void Invalidate_Warm_Constraint(int idx)
    {
        if (!Has_Warm_Start)
        {
            return;
        }
        int dst = 0;
        for (int i = 0; i < Warm_Count; ++i)
        {
            if (Warm_Idx[i] != idx)
            {
                Warm_Idx[dst] = Warm_Idx[i];
                Warm_Sense[dst] = Warm_Sense[i];
                ++dst;
            }
        }
        Warm_Count = dst;
    }

    void Set_Fallback_Out()
    {
        if (!Initialized)
        {
            for (int i = 0; i < Var_Dim; ++i)
            {
                Out_Double[i] = 0.0;
                Out.Data[i] = 0.0f;
            }
            return;
        }
        for (int i = 0; i < Var_Dim; ++i)
        {
            double val = 0.0;
            if (Enabled[i])
            {
                if (isfinite(Lower[i]) && val < Lower[i])
                {
                    val = Lower[i];
                }
                if (isfinite(Upper[i]) && val > Upper[i])
                {
                    val = Upper[i];
                }
            }
            Out_Double[i] = isfinite(val) ? val : 0.0;
            Out.Data[i] = (float) Clamp_To_Float_Range(Out_Double[i]);
        }
    }

    // 离线缓存：压缩上三角 Cholesky 因子 R 与预白化的简单变量界行。
    double R_Factor[TRI_SIZE] = {};
    double Simple_M[TRI_SIZE] = {};
    double Simple_Scale[Var_Dim] = {};

    // 一般线性约束原始法向量（专职最终认证）与白化缓存（专职求解）。
    double A_Original[Constraint_Dim][Var_Dim] = {};
    double M_A[Constraint_Dim][Var_Dim] = {};
    double Scale_A[Constraint_Dim] = {};

    // 原始与白化上下界（0..Var_Dim-1 为简单界，Var_Dim..TOTAL-1 为一般约束）。
    double Lower[TOTAL_CONSTRAINTS] = {};
    double Upper[TOTAL_CONSTRAINTS] = {};
    double Hat_Lower[TOTAL_CONSTRAINTS] = {};
    double Hat_Upper[TOTAL_CONSTRAINTS] = {};
    bool Enabled[TOTAL_CONSTRAINTS] = {};
    bool Is_Equality[TOTAL_CONSTRAINTS] = {};

    // 在线活动集及 LDLᵀ 因子（最多 Var_Dim 个独立行）。
    double Q_W[Var_Dim][Var_Dim] = {};
    double L_W[Var_Dim][Var_Dim] = {};
    double D_W[Var_Dim] = {};
    double Lambda[Var_Dim] = {};
    int W_Idx[Var_Dim] = {};
    int8_t W_Sense[Var_Dim] = {};
    bool In_Working[TOTAL_CONSTRAINTS] = {};
    int W_Count = 0;

    // 活动集热启动记录。
    int Warm_Idx[Var_Dim] = {};
    int8_t Warm_Sense[Var_Dim] = {};
    int Warm_Count = 0;
    bool Has_Warm_Start = false;

    // 输出与诊断。
    double Out_Double[Var_Dim] = {};
    Vector Out;
    double Primal_Tol = 1.0e-7;
    double Dual_Tol = 1.0e-9;
    double Last_Primal_Residual = 0.0;
    double Last_Dual_Residual = 0.0;
    uint32_t Iteration_Limit = 64;
    uint32_t Iterations = 0;
    uint32_t Hessian_Factorizations = 0;
    uint32_t Refactorizations = 0;
    Enum_QP_Status Status = QP_NOT_INITIALIZED;
    bool Initialized = false;
    bool Warm_Start = true;
};

#endif
