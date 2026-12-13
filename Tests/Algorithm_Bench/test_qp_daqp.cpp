#include "alg_qp_daqp.h"
#include "bench_common.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>
#include <vector>

namespace
{

static bench::Suite *Current_Suite = NULL;

static uint32_t Next_Rng(uint32_t &state)
{
    state = state * 1664525U + 1013904223U;
    return state;
}

static double Uniform_Double(uint32_t &state, double lo, double hi)
{
    const double u = (double) (Next_Rng(state) >> 8) / 16777216.0;
    return lo + (hi - lo) * u;
}

// 独立高斯全主元消元，用于暴力活动集枚举求解 KKT 鞍点方程。
static bool Solve_Dense_Linear(int dim, const double *a_in, const double *b_in, double *x_out)
{
    double mat[12][13];
    if (dim <= 0 || dim > 12)
    {
        return false;
    }
    for (int i = 0; i < dim; ++i)
    {
        for (int j = 0; j < dim; ++j)
        {
            mat[i][j] = a_in[i * dim + j];
        }
        mat[i][dim] = b_in[i];
    }
    for (int col = 0; col < dim; ++col)
    {
        int piv = col;
        double best = fabs(mat[col][col]);
        for (int row = col + 1; row < dim; ++row)
        {
            const double v = fabs(mat[row][col]);
            if (v > best)
            {
                best = v;
                piv = row;
            }
        }
        if (best < 1.0e-12)
        {
            return false;
        }
        if (piv != col)
        {
            for (int j = col; j <= dim; ++j)
            {
                const double tmp = mat[col][j];
                mat[col][j] = mat[piv][j];
                mat[piv][j] = tmp;
            }
        }
        const double diag = mat[col][col];
        for (int j = col; j <= dim; ++j)
        {
            mat[col][j] /= diag;
        }
        for (int row = 0; row < dim; ++row)
        {
            if (row != col)
            {
                const double factor = mat[row][col];
                for (int j = col; j <= dim; ++j)
                {
                    mat[row][j] -= factor * mat[col][j];
                }
            }
        }
    }
    for (int i = 0; i < dim; ++i)
    {
        x_out[i] = mat[i][dim];
        if (!isfinite(x_out[i]))
        {
            return false;
        }
    }
    return true;
}

struct Linear_Ineq
{
    double Row[4];
    double Bound;
    bool Is_Eq;
};

// 独立暴力活动集枚举 Oracle（n <= 4, m <= 12）：遍历所有独立活动集解 KKT，返回全局最优解。
static bool Brute_Force_QP_Oracle(int n, const double *H, const double *g,
                                  const Linear_Ineq *ineqs, int m,
                                  double *z_best, double &obj_best)
{
    bool found = false;
    obj_best = INFINITY;

    // 固定等式约束必在活动集中；其余不等式枚举子集（最多 n 个总活动约束）。
    int eq_indices[12];
    int ineq_indices[12];
    int n_eq = 0;
    int n_ineq = 0;
    for (int i = 0; i < m; ++i)
    {
        if (ineqs[i].Is_Eq)
        {
            eq_indices[n_eq++] = i;
        }
        else
        {
            ineq_indices[n_ineq++] = i;
        }
    }
    if (n_eq > n)
    {
        return false;
    }

    const uint32_t total_masks = (uint32_t) 1 << n_ineq;
    for (uint32_t mask = 0; mask < total_masks; ++mask)
    {
        int active[8];
        int k = 0;
        for (int e = 0; e < n_eq; ++e)
        {
            active[k++] = eq_indices[e];
        }
        for (int b = 0; b < n_ineq; ++b)
        {
            if ((mask & ((uint32_t) 1 << b)) != 0)
            {
                if (k < n)
                {
                    active[k++] = ineq_indices[b];
                }
                else
                {
                    k = n + 1;
                    break;
                }
            }
        }
        if (k > n)
        {
            continue;
        }

        const int dim = n + k;
        double kkt[144];
        double rhs[12];
        for (int i = 0; i < dim * dim; ++i)
        {
            kkt[i] = 0.0;
        }
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                kkt[i * dim + j] = H[i * n + j];
            }
            rhs[i] = -g[i];
        }
        for (int a = 0; a < k; ++a)
        {
            const Linear_Ineq &c = ineqs[active[a]];
            for (int j = 0; j < n; ++j)
            {
                kkt[(n + a) * dim + j] = c.Row[j];
                kkt[j * dim + (n + a)] = c.Row[j];
            }
            rhs[n + a] = c.Bound;
        }

        double sol[12];
        if (!Solve_Dense_Linear(dim, kkt, rhs, sol))
        {
            continue;
        }

        // 检查对偶可行性（所有不等式乘子 >= -1e-9）与原始可行性（所有约束 <= bound + 1e-8）
        bool valid = true;
        for (int a = 0; a < k; ++a)
        {
            if (!ineqs[active[a]].Is_Eq && sol[n + a] < -1.0e-8)
            {
                valid = false;
                break;
            }
        }
        if (!valid)
        {
            continue;
        }
        for (int i = 0; i < m; ++i)
        {
            double val = 0.0;
            for (int j = 0; j < n; ++j)
            {
                val += ineqs[i].Row[j] * sol[j];
            }
            if (ineqs[i].Is_Eq)
            {
                if (fabs(val - ineqs[i].Bound) > 1.0e-7)
                {
                    valid = false;
                    break;
                }
            }
            else if (val > ineqs[i].Bound + 1.0e-7)
            {
                valid = false;
                break;
            }
        }
        if (!valid)
        {
            continue;
        }

        double obj = 0.0;
        for (int i = 0; i < n; ++i)
        {
            double hz = 0.0;
            for (int j = 0; j < n; ++j)
            {
                hz += H[i * n + j] * sol[j];
            }
            obj += 0.5 * sol[i] * hz + g[i] * sol[i];
        }
        if (!found || obj < obj_best)
        {
            found = true;
            obj_best = obj;
            for (int i = 0; i < n; ++i)
            {
                z_best[i] = sol[i];
            }
        }
    }
    return found;
}

// 独立原坐标原始可行性验算（不信任求解器自报残差，直接按原约束矩阵核查最大违例）。
static double Independent_Primal_Violation(int n, const double *z,
                                           const Linear_Ineq *ineqs, int m_ineq)
{
    double max_viol = 0.0;
    for (int c = 0; c < m_ineq; ++c)
    {
        double lhs = 0.0;
        for (int i = 0; i < n; ++i)
        {
            lhs += ineqs[c].Row[i] * z[i];
        }
        const double v = ineqs[c].Is_Eq ? fabs(lhs - ineqs[c].Bound) : (lhs - ineqs[c].Bound);
        if (v > max_viol)
        {
            max_viol = v;
        }
    }
    return max_viol;
}

// 1. 随机 3D 与 4D 混合约束 QP 对照独立暴力活动集枚举 Oracle + 独立原坐标 KKT 验算。
static void Case_Random_QP_Against_Brute_Force_Oracle()
{
    bench::Suite &s = *Current_Suite;

    // 1a. 200 组随机 3D 混合约束 QP
    constexpr int n = 3;
    constexpr int q = 4;
    Class_QP_DAQP<n, q> qp;
    uint32_t rng = 0x51A7BEEFU;
    double max_sol_err = 0.0;
    double max_obj_err = 0.0;
    double max_primal_res = 0.0;
    double max_indep_viol = 0.0;
    int feasible_count = 0;
    int infeasible_count = 0;

    for (int trial = 0; trial < 200; ++trial)
    {
        // 生成随机严格正定 H = M^T M + 0.3 I
        double M[n][n];
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                M[i][j] = Uniform_Double(rng, -1.5, 1.5);
            }
        }
        double H[n * n];
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                double sum = i == j ? 0.3 : 0.0;
                for (int k = 0; k < n; ++k)
                {
                    sum += M[k][i] * M[k][j];
                }
                H[i * n + j] = sum;
            }
        }
        double g[n];
        double lb[n];
        double ub[n];
        for (int i = 0; i < n; ++i)
        {
            g[i] = Uniform_Double(rng, -4.0, 4.0);
            lb[i] = Uniform_Double(rng, -1.5, 0.2);
            ub[i] = lb[i] + Uniform_Double(rng, 0.4, 2.5);
        }

        s.check(qp.Init_From_Double(H, 64, 1.0e-8, 1.0e-10, false), "init random QP");
        s.check(qp.Set_Variable_Bounds_Double(lb, ub), "set random box");

        Linear_Ineq ineqs[12];
        int m_ineq = 0;
        for (int i = 0; i < n; ++i)
        {
            Linear_Ineq lo_c = {};
            lo_c.Row[i] = -1.0;
            lo_c.Bound = -lb[i];
            lo_c.Is_Eq = false;
            ineqs[m_ineq++] = lo_c;

            Linear_Ineq hi_c = {};
            hi_c.Row[i] = 1.0;
            hi_c.Bound = ub[i];
            hi_c.Is_Eq = false;
            ineqs[m_ineq++] = hi_c;
        }

        const int n_gen = 3;
        for (int r = 0; r < n_gen; ++r)
        {
            double row[n];
            for (int j = 0; j < n; ++j)
            {
                row[j] = Uniform_Double(rng, -2.0, 2.0);
            }
            const double c_lo = Uniform_Double(rng, -2.5, 0.5);
            const double c_hi = c_lo + Uniform_Double(rng, 0.2, 3.0);
            s.check(qp.Set_Constraint_Double(r, row, c_lo, c_hi), "set oblique two-sided constraint");

            Linear_Ineq g_lo = {};
            Linear_Ineq g_hi = {};
            for (int j = 0; j < n; ++j)
            {
                g_lo.Row[j] = -row[j];
                g_hi.Row[j] = row[j];
            }
            g_lo.Bound = -c_lo;
            g_hi.Bound = c_hi;
            ineqs[m_ineq++] = g_lo;
            ineqs[m_ineq++] = g_hi;
        }

        double z_oracle[n] = {};
        double obj_oracle = 0.0;
        const bool oracle_ok = Brute_Force_QP_Oracle(n, H, g, ineqs, m_ineq, z_oracle, obj_oracle);
        const bool daqp_ok = qp.Solve_Double(g);

        if (oracle_ok)
        {
            ++feasible_count;
            s.check(daqp_ok && qp.Get_Status() == QP_OPTIMAL, "DAQP finds optimal when oracle feasible");
            double z_sol[n];
            qp.Get_Out_Double(z_sol);
            double obj_sol = 0.0;
            for (int i = 0; i < n; ++i)
            {
                max_sol_err = fmax(max_sol_err, fabs(z_sol[i] - z_oracle[i]));
                double hz = 0.0;
                for (int j = 0; j < n; ++j)
                {
                    hz += H[i * n + j] * z_sol[j];
                }
                obj_sol += 0.5 * z_sol[i] * hz + g[i] * z_sol[i];
            }
            max_obj_err = fmax(max_obj_err, fabs(obj_sol - obj_oracle));
            max_primal_res = fmax(max_primal_res, qp.Get_Last_Primal_Residual());
            max_indep_viol = fmax(max_indep_viol, Independent_Primal_Violation(n, z_sol, ineqs, m_ineq));
        }
        else
        {
            ++infeasible_count;
            s.check(!daqp_ok && qp.Get_Status() == QP_INFEASIBLE, "DAQP detects infeasibility cleanly");
        }
    }

    // 1b. 60 组随机 4D 混合约束 QP 对照独立 4D 暴力枚举 Oracle + 独立原坐标验算
    constexpr int n4 = 4;
    constexpr int q4 = 2;
    Class_QP_DAQP<n4, q4> qp4;
    double max_sol_err_4d = 0.0;
    double max_indep_viol_4d = 0.0;
    int feasible_4d = 0;
    for (int trial = 0; trial < 60; ++trial)
    {
        double M[n4][n4];
        for (int i = 0; i < n4; ++i)
        {
            for (int j = 0; j < n4; ++j)
            {
                M[i][j] = Uniform_Double(rng, -1.2, 1.2);
            }
        }
        double H[n4 * n4];
        for (int i = 0; i < n4; ++i)
        {
            for (int j = 0; j < n4; ++j)
            {
                double sum = i == j ? 0.4 : 0.0;
                for (int k = 0; k < n4; ++k)
                {
                    sum += M[k][i] * M[k][j];
                }
                H[i * n4 + j] = sum;
            }
        }
        double g[n4], lb[n4], ub[n4];
        for (int i = 0; i < n4; ++i)
        {
            g[i] = Uniform_Double(rng, -3.5, 3.5);
            lb[i] = Uniform_Double(rng, -1.2, 0.2);
            ub[i] = lb[i] + Uniform_Double(rng, 0.5, 2.2);
        }
        s.check(qp4.Init_From_Double(H, 64, 1.0e-8, 1.0e-10, false), "init random 4D QP");
        s.check(qp4.Set_Variable_Bounds_Double(lb, ub), "set 4D box");

        Linear_Ineq ineqs[12];
        int m_ineq = 0;
        for (int i = 0; i < n4; ++i)
        {
            Linear_Ineq lo_c = {};
            lo_c.Row[i] = -1.0;
            lo_c.Bound = -lb[i];
            ineqs[m_ineq++] = lo_c;

            Linear_Ineq hi_c = {};
            hi_c.Row[i] = 1.0;
            hi_c.Bound = ub[i];
            ineqs[m_ineq++] = hi_c;
        }
        for (int r = 0; r < q4; ++r)
        {
            double row[n4];
            for (int j = 0; j < n4; ++j)
            {
                row[j] = Uniform_Double(rng, -1.5, 1.5);
            }
            const double c_lo = Uniform_Double(rng, -2.0, 0.4);
            const double c_hi = c_lo + Uniform_Double(rng, 0.3, 2.5);
            s.check(qp4.Set_Constraint_Double(r, row, c_lo, c_hi), "set 4D general constraint");

            Linear_Ineq g_lo = {}, g_hi = {};
            for (int j = 0; j < n4; ++j)
            {
                g_lo.Row[j] = -row[j];
                g_hi.Row[j] = row[j];
            }
            g_lo.Bound = -c_lo;
            g_hi.Bound = c_hi;
            ineqs[m_ineq++] = g_lo;
            ineqs[m_ineq++] = g_hi;
        }

        double z_oracle[n4] = {};
        double obj_oracle = 0.0;
        const bool oracle_ok = Brute_Force_QP_Oracle(n4, H, g, ineqs, m_ineq, z_oracle, obj_oracle);
        const bool daqp_ok = qp4.Solve_Double(g);
        if (oracle_ok)
        {
            ++feasible_4d;
            s.check(daqp_ok && qp4.Get_Status() == QP_OPTIMAL, "4D DAQP finds optimal");
            double z_sol[n4];
            qp4.Get_Out_Double(z_sol);
            for (int i = 0; i < n4; ++i)
            {
                max_sol_err_4d = fmax(max_sol_err_4d, fabs(z_sol[i] - z_oracle[i]));
            }
            max_indep_viol_4d = fmax(max_indep_viol_4d, Independent_Primal_Violation(n4, z_sol, ineqs, m_ineq));
        }
        else
        {
            s.check(!daqp_ok && qp4.Get_Status() == QP_INFEASIBLE, "4D DAQP detects infeasibility");
        }
    }

    s.metric("random_200_max_solution_error", max_sol_err, "var");
    s.metric("random_200_max_objective_error", max_obj_err, "cost");
    s.metric("random_200_max_primal_residual", max_primal_res, "constraint");
    s.metric("random_200_max_independent_primal_violation", max_indep_viol, "constraint");
    s.metric("random_4d_max_solution_error", max_sol_err_4d, "var");
    s.check(feasible_count > 100 && infeasible_count > 0 && feasible_4d > 30,
            "covered feasible and infeasible 3D & 4D random QPs");
    s.check(max_sol_err < 1.0e-7 && max_obj_err < 1.0e-7 && max_primal_res < 1.0e-7 &&
                max_indep_viol < 1.0e-7 && max_sol_err_4d < 1.0e-7 && max_indep_viol_4d < 1.0e-7,
            "all feasible 3D & 4D random QPs match brute-force KKT oracle & independent primal checks");
}

// 2. 边界与病态/退化/重复/相反/近平行/等式混合/活动集首中尾删除/热启动回归。
static void Case_Degenerate_Infeasible_Equality_And_WarmStart()
{
    bench::Suite &s = *Current_Suite;

    // 2a. 重复、相反、平行更紧约束与等式混合
    {
        Class_QP_DAQP<3, 10> qp;
        const double H[9] = {2.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 2.0};
        const double g[3] = {-6.0, -4.0, -2.0}; // 无约束解 (3, 2, 1)
        s.check(qp.Init_From_Double(H), "init 3D identity*2");

        // 等式 z0 + z1 + z2 = 2，外加重复一致等式 2z0 + 2z1 + 2z2 = 4
        const double eq1[3] = {1.0, 1.0, 1.0};
        const double eq2[3] = {2.0, 2.0, 2.0};
        s.check(qp.Set_Constraint_Double(0, eq1, 2.0, 2.0), "equality 1");
        s.check(qp.Set_Constraint_Double(1, eq2, 4.0, 4.0), "redundant consistent equality 2");

        // 平行更紧约束：z0 <= 2.0 与 z0 <= 1.0 与 2*z0 <= 2.0
        const double p1[3] = {1.0, 0.0, 0.0};
        const double p2[3] = {2.0, 0.0, 0.0};
        s.check(qp.Set_Constraint_Double(2, p1, -INFINITY, 2.0), "looser parallel");
        s.check(qp.Set_Constraint_Double(3, p1, -INFINITY, 1.0), "tighter parallel");
        s.check(qp.Set_Constraint_Double(4, p2, -INFINITY, 2.0), "duplicate scaled parallel");
        // 近乎平行约束
        const double near_p[3] = {1.0, 1.0e-4, 0.0};
        s.check(qp.Set_Constraint_Double(5, near_p, -INFINITY, 1.5), "nearly parallel");
        // 零法向量冗余约束（0 in [-1, 1]）
        const double zero_row[3] = {0.0, 0.0, 0.0};
        s.check(qp.Set_Constraint_Double(6, zero_row, -1.0, 1.0), "zero-row vacuous");

        s.check(qp.Solve_Double(g) && qp.Get_Status() == QP_OPTIMAL, "mixed equality + redundant + near-parallel optimal");
        double z[3];
        qp.Get_Out_Double(z);
        // 解析解：z0 = 1, 剩余 min (z1-2)^2 + (z2-1)^2 s.t. z1+z2=1 -> z1=1, z2=0
        const double err = fmax(fabs(z[0] - 1.0), fmax(fabs(z[1] - 1.0), fabs(z[2] - 0.0)));
        s.check(err < 1.0e-8, "mixed equality + duplicate parallel exact optimum (1, 1, 0)");

        // 注入不一致等式 2z0+2z1+2z2 = 5 -> 必须判 QP_INFEASIBLE
        s.check(qp.Set_Constraint_Double(1, eq2, 5.0, 5.0), "inconsistent equality");
        s.check(!qp.Solve_Double(g) && qp.Get_Status() == QP_INFEASIBLE, "inconsistent equalities detected as infeasible");

        // 恢复等式并注入零法向量不可行（0 in [0.5, 1.0]）
        s.check(qp.Set_Constraint_Double(1, eq2, 4.0, 4.0), "restore eq");
        s.check(qp.Set_Constraint_Double(6, zero_row, 0.5, 1.0), "zero-row infeasible");
        s.check(!qp.Solve_Double(g) && qp.Get_Status() == QP_INFEASIBLE, "zero-row infeasibility detected");

        // 清除零行，注入相反不可行约束 z0 <= 1 与 z0 >= 1.5
        s.check(qp.Disable_Constraint(6), "disable zero row");
        s.check(qp.Set_Constraint_Double(7, p1, 1.5, INFINITY), "contradictory lower bound");
        s.check(!qp.Solve_Double(g) && qp.Get_Status() == QP_INFEASIBLE, "contradictory parallel inequalities infeasible");
    }

    // 2b. 退化顶点（多于 n 条约束同交于一点）防循环测试 + 活动集首/中/尾删除与热启动对照
    {
        Class_QP_DAQP<4, 12> qp_cold;
        Class_QP_DAQP<4, 12> qp_warm;
        const double H[16] = {
            4.0, 0.5, 0.0, 0.0,
            0.5, 3.0, 0.4, 0.0,
            0.0, 0.4, 2.5, 0.3,
            0.0, 0.0, 0.3, 2.0
        };
        s.check(qp_cold.Init_From_Double(H, 64, 1.0e-8, 1.0e-10, false), "init cold");
        s.check(qp_warm.Init_From_Double(H, 64, 1.0e-8, 1.0e-10, true), "init warm");
        const double lb[4] = {-1.0, -1.0, -1.0, -1.0};
        const double ub[4] = {1.0, 1.0, 1.0, 1.0};
        s.check(qp_cold.Set_Variable_Bounds_Double(lb, ub) && qp_warm.Set_Variable_Bounds_Double(lb, ub), "box");

        // 在 (1,1,1,1) 处交汇 6 条退化超平面
        const double rows[6][4] = {
            {1.0, 1.0, 0.0, 0.0},
            {0.0, 1.0, 1.0, 0.0},
            {0.0, 0.0, 1.0, 1.0},
            {1.0, 0.0, 1.0, 0.0},
            {1.0, 1.0, 1.0, 0.0},
            {1.0, 1.0, 1.0, 1.0}
        };
        const double rhs_hi[6] = {2.0, 2.0, 2.0, 2.0, 3.0, 4.0};
        for (int r = 0; r < 6; ++r)
        {
            s.check(qp_cold.Set_Constraint_Double(r, rows[r], -4.0, rhs_hi[r]) &&
                    qp_warm.Set_Constraint_Double(r, rows[r], -4.0, rhs_hi[r]),
                    "degenerate vertex constraints");
        }

        // 沿旋转梯度轨迹连续求解，触发活动集首/中/尾删除与热启动收益
        uint32_t cold_iters = 0;
        uint32_t warm_iters = 0;
        double max_diff = 0.0;
        for (int t = 0; t < 80; ++t)
        {
            const double ang = 0.08 * (double) t;
            const double g[4] = {
                -6.0 * cos(ang),
                -6.0 * sin(ang),
                -5.0 * cos(0.7 * ang + 0.5),
                -5.0 * sin(0.5 * ang + 1.0)
            };
            s.check(qp_cold.Solve_Double(g) && qp_warm.Solve_Double(g), "degenerate trajectory both optimal");
            cold_iters += qp_cold.Get_Iterations();
            warm_iters += qp_warm.Get_Iterations();
            double zc[4], zw[4];
            qp_cold.Get_Out_Double(zc);
            qp_warm.Get_Out_Double(zw);
            for (int i = 0; i < 4; ++i)
            {
                max_diff = fmax(max_diff, fabs(zc[i] - zw[i]));
            }
        }
        s.metric("warm_vs_cold_max_diff", max_diff, "var");
        s.metric("warm_vs_cold_iter_ratio", (double) warm_iters / (double) cold_iters, "ratio");
        s.check(max_diff < 1.0e-8 && warm_iters < cold_iters,
                "warm start matches cold start identically with fewer total iterations");
    }

    // 2c. 非正定 Hessian、NaN/Inf、反界拒绝、重配失败保留、迭代触顶恢复
    {
        Class_QP_DAQP<2, 2> qp;
        const float not_pd[4] = {1.0f, 2.0f, 2.0f, 1.0f};
        const float asym[4] = {2.0f, 1.0f, 0.0f, 2.0f};
        const float good_h[4] = {2.0f, 0.0f, 0.0f, 2.0f};
        s.check(!qp.Init(Class_Matrix_f32<2, 2>(not_pd)) && qp.Get_Status() == QP_NOT_POSITIVE_DEFINITE,
                "indefinite Hessian rejected");
        s.check(!qp.Init(Class_Matrix_f32<2, 2>(asym)), "asymmetric Hessian rejected");
        s.check(qp.Init(Class_Matrix_f32<2, 2>(good_h), 1), "init with 1-iter cap");
        const float lo[2] = {-1.0f, -1.0f};
        const float hi[2] = {1.0f, 1.0f};
        const float bad_lo[2] = {2.0f, 0.0f};
        s.check(!qp.Set_Variable_Bounds(Class_Matrix_f32<2, 1>(bad_lo), Class_Matrix_f32<2, 1>(hi)),
                "reversed bounds rejected");
        s.check(qp.Set_Variable_Bounds(Class_Matrix_f32<2, 1>(lo), Class_Matrix_f32<2, 1>(hi)), "valid bounds");
        // 重配失败保留旧有效配置
        s.check(!qp.Init(Class_Matrix_f32<2, 2>(not_pd)), "failed reinit keeps old config");
        const float g_nan[2] = {NAN, 0.0f};
        s.check(!qp.Solve(Class_Matrix_f32<2, 1>(g_nan)) && qp.Get_Status() == QP_INVALID_ARGUMENT,
                "NaN gradient rejected");
        // 1 步上限在需要 2 个约束激活时返回 QP_MAX_ITERATIONS，随后正常解可恢复
        const float g_corner[2] = {-5.0f, -5.0f};
        s.check(!qp.Solve(Class_Matrix_f32<2, 1>(g_corner)) && qp.Get_Status() == QP_MAX_ITERATIONS,
                "hits 1-iter cap cleanly");
        s.check(qp.Init(Class_Matrix_f32<2, 2>(good_h), 32) &&
                qp.Set_Variable_Bounds(Class_Matrix_f32<2, 1>(lo), Class_Matrix_f32<2, 1>(hi)) &&
                qp.Solve(Class_Matrix_f32<2, 1>(g_corner)) && qp.Is_Converged(),
                "recovers cleanly with normal iteration budget");
    }

    // 2d. B1 近线性相关可行反例、数值秩亏与变量盒 Farkas 认证
    {
        Class_QP_DAQP<2, 2> qp;
        const double H[4] = {1.0, 0.0, 0.0, 1.0};
        const double g[2] = {0.0, 0.0};
        const double r0[2] = {1.0, 0.0};
        const double r1[2] = {1.0, 1.0e-7};
        // 近相关等式：x = 0, x + 1e-7 y = 1e-5 -> 最优解 (0, 100)
        s.check(qp.Init_From_Double(H) &&
                qp.Set_Constraint_Double(0, r0, 0.0, 0.0) &&
                qp.Set_Constraint_Double(1, r1, 1.0e-5, 1.0e-5) &&
                qp.Solve_Double(g) && qp.Get_Status() == QP_OPTIMAL,
                "B1 near-dependent feasible equalities solve to optimal");
        double z[2] = {};
        qp.Get_Out_Double(z);
        s.check(fabs(z[0]) < 1.0e-7 && fabs(z[1] - 100.0) < 1.0e-5,
                "B1 near-dependent equalities solution (0, 100)");

        // 近相关不等式：x = 0, x + 1e-7 y >= 1e-5 -> 最优解 (0, 100)
        s.check(qp.Init_From_Double(H) &&
                qp.Set_Constraint_Double(0, r0, 0.0, 0.0) &&
                qp.Set_Constraint_Double(1, r1, 1.0e-5, INFINITY) &&
                qp.Solve_Double(g) && qp.Get_Status() == QP_OPTIMAL,
                "B1 near-dependent feasible inequality solves to optimal");
        qp.Get_Out_Double(z);
        s.check(fabs(z[0]) < 1.0e-7 && fabs(z[1] - 100.0) < 1.0e-5,
                "B1 near-dependent inequality solution (0, 100)");

        // 极端近相关（1e-8 夹角，无界 y）不可误判为 QP_INFEASIBLE，须返回 QP_NUMERICAL_FAILURE
        const double r_extreme[2] = {1.0, 1.0e-8};
        s.check(qp.Init_From_Double(H) &&
                qp.Set_Constraint_Double(0, r0, 0.0, 0.0) &&
                qp.Set_Constraint_Double(1, r_extreme, 1.0e-5, INFINITY),
                "init extreme near-dependent unbounded");
        s.check(!qp.Solve_Double(g) && qp.Get_Status() == QP_NUMERICAL_FAILURE,
                "B1 extreme near-dependent unbounded returns QP_NUMERICAL_FAILURE, never QP_INFEASIBLE");

        // 加上有限变量盒 |y| <= 100 后，1e-8*y <= 1e-6 < 1e-5 可在变量盒上严格证伪 -> QP_INFEASIBLE
        const double box_lo[2] = {-100.0, -100.0};
        const double box_hi[2] = {100.0, 100.0};
        s.check(qp.Set_Variable_Bounds_Double(box_lo, box_hi) &&
                !qp.Solve_Double(g) && qp.Get_Status() == QP_INFEASIBLE,
                "B1 box-bounded Farkas strictly certifies infeasibility");

        // B1-R3: 三维多级近相关可行反例（最优解 (0, 0, 64)），无论等式/不等式、有盒 [-256,256] 或无盒，
        // 绝不得因 alpha_l1 放大而误判为 QP_INFEASIBLE。
        Class_QP_DAQP<3, 3> qp3;
        const float h3[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
        const float g3[3] = {0.0f, 0.0f, 0.0f};
        const float c0[3] = {1.0f, 0.0f, 0.0f};
        const float c1[3] = {1.0f, 1.0f / 1048576.0f, 0.0f};        // x + 2^-20 y = 0
        const float c2[3] = {0.0f, 1.0f, 1.0f / 67108864.0f};       // y + 2^-26 z >= / == 2^-20
        const float rhs2 = 1.0f / 1048576.0f;
        const float b3_lo[3] = {-256.0f, -256.0f, -256.0f};
        const float b3_hi[3] = {256.0f, 256.0f, 256.0f};
        for (int is_eq = 0; is_eq < 2; ++is_eq)
        {
            for (int with_box = 0; with_box < 2; ++with_box)
            {
                s.check(qp3.Init(Class_Matrix_f32<3, 3>(h3)) &&
                        qp3.Set_Constraint(0, Class_Matrix_f32<3, 1>(c0), 0.0f, 0.0f) &&
                        qp3.Set_Constraint(1, Class_Matrix_f32<3, 1>(c1), 0.0f, 0.0f) &&
                        qp3.Set_Constraint(2, Class_Matrix_f32<3, 1>(c2), rhs2, is_eq ? rhs2 : INFINITY),
                        "B1-R3 init 3D multi-level near-dependent probe");
                if (with_box)
                {
                    s.check(qp3.Set_Variable_Bounds(Class_Matrix_f32<3, 1>(b3_lo),
                                                    Class_Matrix_f32<3, 1>(b3_hi)),
                            "B1-R3 set [-256, 256] box");
                }
                const bool ok3 = qp3.Solve(Class_Matrix_f32<3, 1>(g3));
                s.check(qp3.Get_Status() != QP_INFEASIBLE,
                        "B1-R3 feasible 3D near-dependent problem must never return QP_INFEASIBLE");
                if (ok3)
                {
                    double z3[3] = {};
                    qp3.Get_Out_Double(z3);
                    s.check(fabs(z3[0]) < 1.0e-6 && fabs(z3[1]) < 1.0e-4 && fabs(z3[2] - 64.0) < 1.0e-2,
                            "B1-R3 if solved, matches (0, 0, 64)");
                }
                else
                {
                    s.check(qp3.Get_Status() == QP_NUMERICAL_FAILURE,
                            "B1-R3 uncertified near-dependent returns QP_NUMERICAL_FAILURE");
                }
            }
        }
        // B1-R4: 无界方向极小非零残差（x=0, x + 2^-47 y >= / == 2^-20，可行解 (0, 2^27)）
        // 绝不得凭绝对残差阈值签发 QP_INFEASIBLE，统一返回 QP_NUMERICAL_FAILURE。
        const float h2_f[4] = {1.0f, 0.0f, 0.0f, 1.0f};
        const float g2_f[2] = {0.0f, 0.0f};
        const float r2_0[2] = {1.0f, 0.0f};
        const float r2_tiny[2] = {1.0f, ldexpf(1.0f, -47)};
        const float rhs_m20 = ldexpf(1.0f, -20);
        for (int is_eq = 0; is_eq < 2; ++is_eq)
        {
            s.check(qp.Init(Class_Matrix_f32<2, 2>(h2_f)) &&
                    qp.Set_Constraint(0, Class_Matrix_f32<2, 1>(r2_0), 0.0f, 0.0f) &&
                    qp.Set_Constraint(1, Class_Matrix_f32<2, 1>(r2_tiny), rhs_m20, is_eq ? rhs_m20 : INFINITY),
                    "B1-R4 init unbounded 2^-47 residual probe");
            s.check(!qp.Solve(Class_Matrix_f32<2, 1>(g2_f)) && qp.Get_Status() == QP_NUMERICAL_FAILURE,
                    "B1-R4 unbounded tiny residual returns QP_NUMERICAL_FAILURE, never QP_INFEASIBLE");
        }

        // B1-R5: 非对角 H=[[1,1],[1,2]] 使白化后 (-1) 与 (-1+2^-55) 舍入相等，但原始行 x=0 与 x+2^-55 y >= / == 2^-20
        // 并不平行（精确解 (0, 2^35)），无论等式/不等式及有盒/无盒均不得返回 QP_INFEASIBLE。
        const float h_r5[4] = {1.0f, 1.0f, 1.0f, 2.0f};
        const float r_r5_1[2] = {1.0f, ldexpf(1.0f, -55)};
        const float box_r5_lo[2] = {-ldexpf(1.0f, 36), -ldexpf(1.0f, 36)};
        const float box_r5_hi[2] = {ldexpf(1.0f, 36), ldexpf(1.0f, 36)};
        for (int is_eq = 0; is_eq < 2; ++is_eq)
        {
            for (int with_box = 0; with_box < 2; ++with_box)
            {
                s.check(qp.Init(Class_Matrix_f32<2, 2>(h_r5)) &&
                        qp.Set_Constraint(0, Class_Matrix_f32<2, 1>(r2_0), 0.0f, 0.0f) &&
                        qp.Set_Constraint(1, Class_Matrix_f32<2, 1>(r_r5_1), rhs_m20, is_eq ? rhs_m20 : INFINITY),
                        "B1-R5 init whitening-collision non-parallel probe");
                if (with_box)
                {
                    s.check(qp.Set_Variable_Bounds(Class_Matrix_f32<2, 1>(box_r5_lo),
                                                   Class_Matrix_f32<2, 1>(box_r5_hi)),
                            "B1-R5 set finite box covering (0, 2^35)");
                }
                s.check(!qp.Solve(Class_Matrix_f32<2, 1>(g2_f)) && qp.Get_Status() == QP_NUMERICAL_FAILURE,
                        "B1-R5 whitening collision never falsely proves QP_INFEASIBLE");
            }
        }

        // B1-R6: 非二次幂乘法舍入伪共线（3x + y = 0 与 x + fl(1/3)y >= / == 2^-20，精确可行解 (2^34, -3*2^34)）
        // 仅允许精确二次幂比例进入快速平行证书路径，四组组合均不得误判 QP_INFEASIBLE。
        const double h_r6[4] = {1.0, 0.0, 0.0, 1.0};
        const double g_r6[2] = {0.0, 0.0};
        const double row_r6_0[2] = {3.0, 1.0};
        const double row_r6_1[2] = {1.0, 1.0 / 3.0};
        const double rhs_r6 = ldexp(1.0, -20);
        const double box_r6_lo[2] = {-ldexp(1.0, 36), -ldexp(1.0, 36)};
        const double box_r6_hi[2] = {ldexp(1.0, 36), ldexp(1.0, 36)};
        for (int is_eq = 0; is_eq < 2; ++is_eq)
        {
            for (int with_box = 0; with_box < 2; ++with_box)
            {
                s.check(qp.Init_From_Double(h_r6) &&
                        qp.Set_Constraint_Double(0, row_r6_0, 0.0, 0.0) &&
                        qp.Set_Constraint_Double(1, row_r6_1, rhs_r6, is_eq ? rhs_r6 : INFINITY),
                        "B1-R6 init non-power-of-two multiplication rounding probe");
                if (with_box)
                {
                    s.check(qp.Set_Variable_Bounds_Double(box_r6_lo, box_r6_hi),
                            "B1-R6 set finite box +-2^36");
                }
                s.check(!qp.Solve_Double(g_r6) && qp.Get_Status() == QP_NUMERICAL_FAILURE,
                        "B1-R6 non-power-of-two ratio never falsely proves QP_INFEASIBLE");
            }
        }
    }

    // 2e. B2 大数消减、无关大变量、非对角白化相消与 float 最终认证 + B3 未初始化栈实例与 float 溢出保护
    {
        // B2: min 0.5 z^2 - 1e16 z s.t. z <= 1，白化消减必须被互补松弛 KKT 核查拦截
        Class_QP_DAQP<1, 1> qp1;
        const double H1[1] = {1.0};
        const double g1[1] = {-1.0e16};
        const double lo1[1] = {-INFINITY};
        const double hi1[1] = {1.0};
        s.check(qp1.Init_From_Double(H1) && qp1.Set_Variable_Bounds_Double(lo1, hi1), "init B2 cancellation test");
        s.check(!qp1.Solve_Double(g1) && qp1.Get_Status() == QP_NUMERICAL_FAILURE,
                "B2 catastrophic cancellation rejected by KKT complementarity check");

        // B2-R3a: 无关大变量不得放大一般约束行容差（H=I_2, g=(2^54, -2^38), [1,0]z >= 1）
        Class_QP_DAQP<2, 1> qp2;
        const double H2[4] = {1.0, 0.0, 0.0, 1.0};
        const double g_b2a[2] = {18014398509481984.0, -274877906944.0}; // (2^54, -2^38)
        const double row_x0[2] = {1.0, 0.0};
        s.check(qp2.Init_From_Double(H2) &&
                qp2.Set_Constraint_Double(0, row_x0, 1.0, INFINITY),
                "B2-R3a init unrelated large variable probe");
        s.check(!qp2.Solve_Double(g_b2a) && qp2.Get_Status() == QP_NUMERICAL_FAILURE,
                "B2-R3a unrelated large z1 does not relax [1,0]z>=1 KKT check");

        // B2-R3b: 较小尺度大权重行（g=(2^17, -2), 2^20 z0 >= 2^-16），不得以 1.5e-5 违例通过 QP_OPTIMAL
        const double g_b2b[2] = {131072.0, -2.0};
        const double row_scaled[2] = {1048576.0, 0.0};
        const double rhs_small = 1.0 / 65536.0;
        s.check(qp2.Init_From_Double(H2) &&
                qp2.Set_Constraint_Double(0, row_scaled, rhs_small, INFINITY),
                "B2-R3b init scaled row cancellation probe");
        const bool ok_b2b = qp2.Solve_Double(g_b2b);
        if (ok_b2b)
        {
            double z2[2] = {};
            qp2.Get_Out_Double(z2);
            s.check(rhs_small - 1048576.0 * z2[0] <= 2.0e-7, "B2-R3b if optimal, true primal violation <= 2e-7");
        }
        else
        {
            s.check(qp2.Get_Status() == QP_NUMERICAL_FAILURE,
                    "B2-R3b whitening cancellation rejected with QP_NUMERICAL_FAILURE");
        }

        // B2-R4a: 非对角 Hessian（H=[[1,1],[1,2]], g=(0, -2^54), [1,0]z >= 1）白化相消必须保守拒绝
        const float h_nondiag[4] = {1.0f, 1.0f, 1.0f, 2.0f};
        const float g_nondiag[2] = {0.0f, -ldexpf(1.0f, 54)};
        const float row_x0_f[2] = {1.0f, 0.0f};
        s.check(qp2.Init(Class_Matrix_f32<2, 2>(h_nondiag)) &&
                qp2.Set_Constraint(0, Class_Matrix_f32<2, 1>(row_x0_f), 1.0f, INFINITY),
                "B2-R4a init non-diagonal Hessian whitening cancellation probe");
        s.check(!qp2.Solve(Class_Matrix_f32<2, 1>(g_nondiag)) && qp2.Get_Status() == QP_NUMERICAL_FAILURE,
                "B2-R4a non-diagonal whitening cancellation rejected conservatively");

        // B2-R4b: float Solve() 对最终发布的 float 输出同步执行硬约束认证（19z <= -89）
        const float h1_f[1] = {1.0f};
        const float g1_f[1] = {0.0f};
        const float row19_f[1] = {19.0f};
        s.check(qp1.Init(Class_Matrix_f32<1, 1>(h1_f)) &&
                qp1.Set_Constraint(0, Class_Matrix_f32<1, 1>(row19_f), -INFINITY, -89.0f),
                "B2-R4b init float output certification probe 19z <= -89");
        s.check(!qp1.Solve(Class_Matrix_f32<1, 1>(g1_f)) && qp1.Get_Status() == QP_NUMERICAL_FAILURE,
                "B2-R4b float Solve() rejects float-rounded output violating 19z <= -89 by 4.29e-6");
        const double g1_d[1] = {0.0};
        s.check(qp1.Solve_Double(g1_d) && qp1.Get_Status() == QP_OPTIMAL,
                "B2-R4b Solve_Double() retains full double optimality for 19z <= -89");

        // B2-R5: 计算 Rz 内部相消（H=[[1,1,1],[1,2,1],[1,1,2]], g=(0,1,2^54), z0+z1+z2 >= 0）
        // 原始矩阵 A_Original 配合 Higham gamma_n 误差界必须在 float 和 double 两条路径均保守拒绝。
        Class_QP_DAQP<3, 1> qp3_r5;
        const float h3_r5[9] = {1.0f, 1.0f, 1.0f, 1.0f, 2.0f, 1.0f, 1.0f, 1.0f, 2.0f};
        const float g3_r5[3] = {0.0f, 1.0f, ldexpf(1.0f, 54)};
        const double g3_r5_d[3] = {0.0, 1.0, ldexp(1.0, 54)};
        const float row_sum3[3] = {1.0f, 1.0f, 1.0f};
        s.check(qp3_r5.Init(Class_Matrix_f32<3, 3>(h3_r5)) &&
                qp3_r5.Set_Constraint(0, Class_Matrix_f32<3, 1>(row_sum3), 0.0f, INFINITY),
                "B2-R5 init Rz-cancellation probe");
        s.check(!qp3_r5.Solve(Class_Matrix_f32<3, 1>(g3_r5)) && qp3_r5.Get_Status() == QP_NUMERICAL_FAILURE,
                "B2-R5 float Solve() catches Rz cancellation via A_Original");
        s.check(!qp3_r5.Solve_Double(g3_r5_d) && qp3_r5.Get_Status() == QP_NUMERICAL_FAILURE,
                "B2-R5 Solve_Double() catches Rz cancellation via A_Original");

        // B3a: 未初始化栈对象调用 Solve 不得读取未初始化成员，输出严格清零
        Class_QP_DAQP<2, 2> uninit_qp;
        const float g_zero[2] = {1.0f, -1.0f};
        s.check(!uninit_qp.Solve(Class_Matrix_f32<2, 1>(g_zero)) &&
                uninit_qp.Get_Status() == QP_NOT_INITIALIZED,
                "B3 uninitialized QP fails cleanly");
        double out_d[2] = {99.0, 99.0};
        uninit_qp.Get_Out_Double(out_d);
        s.check(out_d[0] == 0.0 && out_d[1] == 0.0 &&
                uninit_qp.Get_Out().Data[0] == 0.0f && uninit_qp.Get_Out().Data[1] == 0.0f,
                "B3 uninitialized fallback zeroes outputs cleanly");

        // B3b: 纯 float 接口下解超出 FLT_MAX 必须拒绝而非发布 Inf
        const float h_tiny[1] = {1.0e-20f};
        const float g_huge[1] = {-1.0e20f};
        s.check(qp1.Init(Class_Matrix_f32<1, 1>(h_tiny)), "init B3 float overflow test");
        s.check(!qp1.Solve(Class_Matrix_f32<1, 1>(g_huge)) &&
                qp1.Get_Status() == QP_NUMERICAL_FAILURE && qp1.Get_Out().Is_Finite(),
                "B3 double-to-float overflow rejected and fallback stays finite");

        // B3c: 超出 float 范围的双精度下界回退输出保持有限
        const double huge_lo[1] = {1.0e300};
        const double huge_hi[1] = {2.0e300};
        const double nan_g[1] = {NAN};
        s.check(qp1.Init_From_Double(H1) && qp1.Set_Variable_Bounds_Double(huge_lo, huge_hi) &&
                !qp1.Solve_Double(nan_g) && qp1.Get_Out().Is_Finite(),
                "B3 fallback clamps huge double bounds to finite float");
    }

    // 2f. M3-R3 LDL^T 活动集首(pos=0)/中(pos=1,2)/尾(pos=3)行删除与冷启动完整重分解逐项对照
    {
        Class_QP_DAQP<4, 4> qp_warm;
        Class_QP_DAQP<4, 4> qp_ref;
        const double H[16] = {
            3.0, 0.4, 0.2, 0.1,
            0.4, 2.5, 0.3, 0.2,
            0.2, 0.3, 2.2, 0.4,
            0.1, 0.2, 0.4, 2.0
        };
        const double A4[4][4] = {
            {1.0,  0.3,  0.1,  0.0},
            {0.2,  1.0, -0.2,  0.1},
            {-0.1, 0.2,  1.0,  0.3},
            {0.1, -0.1,  0.2,  1.0}
        };
        s.check(qp_ref.Init_From_Double(H, 64, 1.0e-9, 1.0e-11, false), "init cold ref QP");
        for (int r = 0; r < 4; ++r)
        {
            s.check(qp_ref.Set_Constraint_Double(r, A4[r], -INFINITY, 1.0), "set ref constraint");
        }
        const double g_all[4] = {-12.0, -12.0, -12.0, -12.0};
        // 后续分别释放第 0 行（首 pos=0）、第 1/2 行（中 pos=1,2）、第 3 行（尾 pos=3）
        const double g_cases[4][4] = {
            { 12.0, -12.0, -12.0, -12.0}, // 删除首行 pos=0
            {-12.0,  12.0, -12.0, -12.0}, // 删除中行 pos=1
            {-12.0, -12.0,  12.0, -12.0}, // 删除中行 pos=2
            {-12.0, -12.0, -12.0,  12.0}  // 删除尾行 pos=3
        };
        double max_del_err = 0.0;
        for (int c = 0; c < 4; ++c)
        {
            // 按 0 -> 1 -> 2 -> 3 顺序逐条启用约束并热启动求解，确保删除前活动集严格按 [0, 1, 2, 3] 排列
            s.check(qp_warm.Init_From_Double(H, 64, 1.0e-9, 1.0e-11, true), "reinit ordered warm QP");
            for (int r = 0; r < 4; ++r)
            {
                s.check(qp_warm.Set_Constraint_Double(r, A4[r], -INFINITY, 1.0) &&
                        qp_warm.Solve_Double(g_all),
                        "append constraint in deterministic order 0..3");
            }
            // 从有序活动集 [0, 1, 2, 3] 出发，单步释放第 c 个位置（覆盖 pos=0,1,2,3 首/中/尾删除）
            s.check(qp_warm.Solve_Double(g_cases[c]) && qp_warm.Get_Iterations() == 2 &&
                    qp_ref.Solve_Double(g_cases[c]),
                    "deterministic single-drop head/mid/tail active-set deletion solves in 2 iters");
            double zw[4], zr[4];
            qp_warm.Get_Out_Double(zw);
            qp_ref.Get_Out_Double(zr);
            for (int i = 0; i < 4; ++i)
            {
                max_del_err = fmax(max_del_err, fabs(zw[i] - zr[i]));
            }
        }
        s.metric("ldl_head_mid_tail_delete_max_error", max_del_err, "var");
        s.check(max_del_err < 1.0e-11, "LDL^T head/middle/tail rank-1 deletion matches full refactorization");
    }

    // 2g. B6 编译期栈初始化开关核查
    static_assert(!Class_QP_DAQP<32, 64>::ALLOW_STACK_INIT, "Var_Dim=32 must require external workspace");
    static_assert(Class_QP_DAQP<16, 32>::ALLOW_STACK_INIT, "Var_Dim=16 allows stack convenience Init");
}

// 3. RM 风格 4 轮优先级力矩分配 QP（10000 样本长尾耗时与迭代分布统计）。
static void Case_RM_Four_Wheel_Allocation_10k_Tail()
{
    bench::Suite &s = *Current_Suite;

    // 决策变量：4 轮力矩 tau in [-3, 3]^4，加权目标优先保偏航角力矩、次选保 X/Y 合力、最小铜耗
    // 耦合线性不等式：分段线性功率切平面上界（4 条）+ 前后载荷转移力矩和上限（2 条）
    Class_QP_DAQP<4, 6> qp;
    const double H[16] = {
        3.2, 0.6, -0.6, 0.6,
        0.6, 3.2,  0.6, -0.6,
        -0.6, 0.6, 3.2, 0.6,
        0.6, -0.6, 0.6, 3.2
    };
    s.check(qp.Init_From_Double(H, 64, 1.0e-7, 1.0e-9, true), "init 4-wheel allocation QP");
    const double lo[4] = {-3.0, -3.0, -3.0, -3.0};
    const double hi[4] = {3.0, 3.0, 3.0, 3.0};
    s.check(qp.Set_Variable_Bounds_Double(lo, hi), "motor torque limits");

    const double c0[4] = {1.0, 1.0, 1.0, 1.0};
    const double c1[4] = {1.0, -1.0, 1.0, -1.0};
    const double c2[4] = {1.0, 1.0, -1.0, -1.0};
    const double c3[4] = {0.8, 0.5, 0.8, 0.5};
    s.check(qp.Set_Constraint_Double(0, c0, -5.0, 5.0) &&
            qp.Set_Constraint_Double(1, c1, -4.5, 4.5) &&
            qp.Set_Constraint_Double(2, c2, -4.5, 4.5) &&
            qp.Set_Constraint_Double(3, c3, -4.0, 4.0),
            "set coupling constraints");

    constexpr int samples = 10000;
    std::vector<double> times_us;
    std::vector<uint32_t> iters;
    times_us.reserve(samples);
    iters.reserve(samples);
    uint32_t rng = 0x12345678U;
    double max_p_res = 0.0;
    for (int i = 0; i < samples; ++i)
    {
        const double g[4] = {
            Uniform_Double(rng, -12.0, 12.0),
            Uniform_Double(rng, -12.0, 12.0),
            Uniform_Double(rng, -12.0, 12.0),
            Uniform_Double(rng, -12.0, 12.0)
        };
        const bench::Clock::time_point t0 = bench::Clock::now();
        const bool ok = qp.Solve_Double(g);
        const double dt_us = std::chrono::duration<double, std::micro>(bench::Clock::now() - t0).count();
        s.check(ok && qp.Get_Status() == QP_OPTIMAL, "allocation QP optimal");
        max_p_res = fmax(max_p_res, qp.Get_Last_Primal_Residual());
        times_us.push_back(dt_us);
        iters.push_back(qp.Get_Iterations());
    }
    std::sort(times_us.begin(), times_us.end());
    std::sort(iters.begin(), iters.end());
    s.metric("daqp_4d_10k_p50_us", times_us[samples / 2], "us");
    s.metric("daqp_4d_10k_p99_us", times_us[(samples * 99) / 100], "us");
    s.metric("daqp_4d_10k_max_us", times_us[samples - 1], "us");
    s.metric("daqp_4d_10k_max_iters", (double) iters[samples - 1], "iter");
    s.metric("daqp_4d_10k_max_primal_res", max_p_res, "constraint");
    s.check(max_p_res < 1.0e-7, "all 10k solves meet strict KKT primal accuracy");
}

struct Timing_DAQP_Step
{
    Class_QP_DAQP<4, 6> *Qp;
    float operator()(int i) const
    {
        const double phase = 0.01 * (double) (i % 628);
        const double g[4] = {-8.0 * cos(phase), -8.0 * sin(phase), -6.0 * cos(2.0 * phase), 5.0 * sin(phase)};
        Qp->Solve_Double(g);
        return Qp->Get_Out().Data[0];
    }
};

} // namespace

int main(int argc, char **argv)
{
    bench::Suite suite("test_qp_daqp");
    Current_Suite = &suite;

    suite.run("QP", "daqp_random_200_vs_brute_force_oracle", Case_Random_QP_Against_Brute_Force_Oracle);
    suite.run("QP", "daqp_degenerate_infeasible_equality_warmstart", Case_Degenerate_Infeasible_Equality_And_WarmStart);
    suite.run("QP", "daqp_4wheel_allocation_10k_tail", Case_RM_Four_Wheel_Allocation_10k_Tail);

    Class_QP_DAQP<4, 6> timing_qp;
    const double H[16] = {
        3.2, 0.6, -0.6, 0.6,
        0.6, 3.2,  0.6, -0.6,
        -0.6, 0.6, 3.2, 0.6,
        0.6, -0.6, 0.6, 3.2
    };
    const double lo[4] = {-3.0, -3.0, -3.0, -3.0};
    const double hi[4] = {3.0, 3.0, 3.0, 3.0};
    const double c0[4] = {1.0, 1.0, 1.0, 1.0};
    const double c1[4] = {1.0, -1.0, 1.0, -1.0};
    timing_qp.Init_From_Double(H, 64, 1.0e-7, 1.0e-9, true);
    timing_qp.Set_Variable_Bounds_Double(lo, hi);
    timing_qp.Set_Constraint_Double(0, c0, -5.0, 5.0);
    timing_qp.Set_Constraint_Double(1, c1, -4.5, 4.5);
    Timing_DAQP_Step bench_step;
    bench_step.Qp = &timing_qp;
    suite.timing("QP", "daqp_4var_6constraint_warm", 20000, bench_step);

    return suite.finish(argc, argv);
}
