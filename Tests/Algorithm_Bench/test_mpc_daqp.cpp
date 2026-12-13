#include "alg_mpc.h"
#include "alg_mpc_daqp.h"
#include "bench_common.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>
#include <vector>

namespace
{

static bench::Suite *Current_Suite = NULL;

template <int N>
static Class_Matrix_f32<N, 1> Make_Vec(const float *vals)
{
    return Class_Matrix_f32<N, 1>(vals);
}

template <int R, int C>
static Class_Matrix_f32<R, C> Make_Mat(const float *vals)
{
    return Class_Matrix_f32<R, C>(vals);
}

static uint32_t Next_Rng(uint32_t &state)
{
    state = state * 1664525U + 1013904223U;
    return state;
}

static float Uniform_Range(uint32_t &state, float lo, float hi)
{
    const float u = (float) (Next_Rng(state) >> 8) / 16777216.0f;
    return lo + (hi - lo) * u;
}

// 1. 独立验证凝聚数学：对 N=1,3,4,8 显式构造完整稀疏动力学与代价，交叉对照 Class_MPC (ADMM)
//    及解析 DARE 终端解，并覆盖第 0 步耦合约束、纯 x_0 约束与终端约束。
static void Case_Condensed_Oracle_And_CrossCheck_With_ADMM()
{
    bench::Suite &s = *Current_Suite;

    // 1a. N=6 纯盒约束与现有 Class_MPC (ADMM) 交叉验证（含步进预测轨迹与首步控制一致）
    {
        constexpr int N = 6;
        const float a[4] = {1.0f, 0.05f, 0.0f, 1.0f};
        const float b[2] = {0.00125f, 0.05f};
        const float q[4] = {4.0f, 0.0f, 0.0f, 1.0f};
        const float r[1] = {0.1f};
        const float u_lo[1] = {-1.2f};
        const float u_hi[1] = {1.2f};
        const float x_lo[2] = {-0.6f, -0.8f};
        const float x_hi[2] = {0.6f, 0.8f};

        Class_MPC<2, 1, N> mpc_admm;
        Class_MPC_DAQP<2, 1, N, 20> mpc_daqp;
        s.check(mpc_admm.Init(Make_Mat<2, 2>(a), Make_Mat<2, 1>(b),
                              Make_Mat<2, 2>(q), Make_Mat<1, 1>(r), Make_Mat<2, 2>(q),
                              Make_Vec<1>(u_lo), Make_Vec<1>(u_hi), 0.2f, 32, 5.0e-4f, false),
                "init ADMM MPC");
        s.check(mpc_daqp.Init(Make_Mat<2, 2>(a), Make_Mat<2, 1>(b),
                              Make_Mat<2, 2>(q), Make_Mat<1, 1>(r), Make_Mat<2, 2>(q),
                              Make_Vec<1>(u_lo), Make_Vec<1>(u_hi), 64, 1.0e-8, 1.0e-10, true),
                "init DAQP MPC");
        s.check(mpc_admm.Set_State_Bounds(Make_Vec<2>(x_lo), Make_Vec<2>(x_hi)) &&
                mpc_daqp.Set_State_Bounds(Make_Vec<2>(x_lo), Make_Vec<2>(x_hi)),
                "set identical state box");

        const float ref[2] = {0.5f, 0.0f};
        mpc_admm.Set_Ref(Make_Vec<2>(ref));
        mpc_daqp.Set_Ref(Make_Vec<2>(ref));

        double max_u_diff = 0.0;
        double max_x_diff = 0.0;
        const float states[4][2] = {
            {-0.3f, 0.1f}, {0.1f, 0.5f}, {0.45f, 0.2f}, {-0.5f, -0.2f}
        };
        for (int k = 0; k < 4; ++k)
        {
            mpc_admm.Set_Now(Make_Vec<2>(states[k]));
            mpc_daqp.Set_Now(Make_Vec<2>(states[k]));
            s.check(mpc_admm.TIM_Calculate_PeriodElapsedCallback(),
                    "ADMM feasible on box problem");
            s.check(mpc_daqp.TIM_Calculate_PeriodElapsedCallback() && mpc_daqp.Is_Converged(),
                    "DAQP converged on box problem");
            for (int step = 0; step < N; ++step)
            {
                Class_Matrix_f32<1, 1> ua, ud;
                Class_Matrix_f32<2, 1> xa, xd;
                s.check(mpc_admm.Get_Predicted_Input(step, ua) && mpc_daqp.Get_Predicted_Input(step, ud), "pred u");
                s.check(mpc_admm.Get_Predicted_State(step + 1, xa) && mpc_daqp.Get_Predicted_State(step + 1, xd), "pred x");
                max_u_diff = fmax(max_u_diff, fabs((double) ua.Data[0] - (double) ud.Data[0]));
                max_x_diff = fmax(max_x_diff, fmax(fabs((double) xa.Data[0] - (double) xd.Data[0]),
                                                   fabs((double) xa.Data[1] - (double) xd.Data[1])));
            }
        }
        s.metric("daqp_vs_admm_box_u_diff", max_u_diff, "control");
        s.metric("daqp_vs_admm_box_x_diff", max_x_diff, "state");
        s.check(max_u_diff < 5.0e-3 && max_x_diff < 2.0e-3, "DAQP MPC and ADMM MPC agree on box-constrained problem");
        s.check(mpc_daqp.Get_Hessian_Factorizations() == 1, "Hessian factorized only once");
    }

    // 1b. 独立全稀疏等式 KKT Oracle（N=3，变量为 [x1,x2,x3,u0,u1,u2] 共 9 维 + 6 条动力学等式 + 1 条终端等式）
    {
        constexpr int N = 3;
        const float a[4] = {0.95f, 0.1f, -0.05f, 0.90f};
        const float b[2] = {0.02f, 0.15f};
        const float q[4] = {3.0f, 0.2f, 0.2f, 1.0f};
        const float p[4] = {5.0f, 0.1f, 0.1f, 2.0f};
        const float r[1] = {0.4f};
        const float u_lo[1] = {-10.0f};
        const float u_hi[1] = {10.0f};
        const float x0[2] = {0.8f, -0.3f};
        const float r1[2] = {0.3f, 0.1f};
        const float r2[2] = {0.2f, 0.05f};
        const float r3[2] = {0.1f, 0.0f};
        const Class_Matrix_f32<2, 1> refs[N] = {Make_Vec<2>(r1), Make_Vec<2>(r2), Make_Vec<2>(r3)};

        Class_MPC_DAQP<2, 1, N, 8> mpc;
        s.check(mpc.Init(Make_Mat<2, 2>(a), Make_Mat<2, 1>(b),
                         Make_Mat<2, 2>(q), Make_Mat<1, 1>(r), Make_Mat<2, 2>(p),
                         Make_Vec<1>(u_lo), Make_Vec<1>(u_hi), 64, 1.0e-9, 1.0e-11, false),
                "init N=3 sparse-KKT check MPC");
        s.check(mpc.Set_Ref_Trajectory(refs, N), "set N=3 ref trajectory");
        const float cf[2] = {1.0f, 0.5f};
        s.check(mpc.Set_Terminal_Constraint(0, Make_Vec<2>(cf), 0.2f, 0.2f), "terminal eq x3[0]+0.5*x3[1]=0.2");
        mpc.Set_Now(Make_Vec<2>(x0));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback() && mpc.Is_Converged(), "N=3 MPC optimal");

        // 构造独立 16x16 稀疏鞍点 KKT 系统：[H_s, E^T; E, 0] [y; nu] = [-g_s; e_rhs]
        // y = [x1(0..1), x2(2..3), x3(4..5), u0(6), u1(7), u2(8)] (9 vars)
        // E: 6 条动力学等式 (x_{k+1} - A x_k - B u_k = 0) + 1 条终端等式 (cf^T x3 = 0.2) (7 eqs)
        constexpr int dim = 16;
        double mat[dim][dim + 1] = {};
        const float *W_arr[3] = {q, q, p};
        const float *ref_arr[3] = {r1, r2, r3};
        for (int k = 0; k < 3; ++k)
        {
            const int xo = 2 * k;
            for (int i = 0; i < 2; ++i)
            {
                double gr = 0.0;
                for (int j = 0; j < 2; ++j)
                {
                    mat[xo + i][xo + j] = (double) W_arr[k][i * 2 + j];
                    gr += (double) W_arr[k][i * 2 + j] * (double) ref_arr[k][j];
                }
                mat[xo + i][dim] = gr; // -(-W*ref) = +W*ref
            }
            mat[6 + k][6 + k] = (double) r[0];
        }
        // 动力学等式
        for (int k = 0; k < 3; ++k)
        {
            const int eq_row = 9 + 2 * k;
            for (int i = 0; i < 2; ++i)
            {
                // +x_{k+1}[i] - B[i]*u_k - (k>0 ? A x_k : A x_0) = 0
                mat[eq_row + i][2 * k + i] = 1.0;
                mat[2 * k + i][eq_row + i] = 1.0;
                mat[eq_row + i][6 + k] = -(double) b[i];
                mat[6 + k][eq_row + i] = -(double) b[i];
                if (k == 0)
                {
                    mat[eq_row + i][dim] = (double) a[i * 2 + 0] * (double) x0[0] +
                                           (double) a[i * 2 + 1] * (double) x0[1];
                }
                else
                {
                    for (int j = 0; j < 2; ++j)
                    {
                        mat[eq_row + i][2 * (k - 1) + j] = -(double) a[i * 2 + j];
                        mat[2 * (k - 1) + j][eq_row + i] = -(double) a[i * 2 + j];
                    }
                }
            }
        }
        // 终端等式 cf^T x3 = 0.2
        mat[15][4] = (double) cf[0];
        mat[4][15] = (double) cf[0];
        mat[15][5] = (double) cf[1];
        mat[5][15] = (double) cf[1];
        mat[15][dim] = 0.2;

        // 高斯全主元消元解 16x16 稀疏 KKT
        for (int col = 0; col < dim; ++col)
        {
            int piv = col;
            double best = fabs(mat[col][col]);
            for (int row = col + 1; row < dim; ++row)
            {
                if (fabs(mat[row][col]) > best)
                {
                    best = fabs(mat[row][col]);
                    piv = row;
                }
            }
            s.check(best > 1.0e-12, "sparse KKT nonsingular");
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
                    const double f = mat[row][col];
                    for (int j = col; j <= dim; ++j)
                    {
                        mat[row][j] -= f * mat[col][j];
                    }
                }
            }
        }

        double sparse_err = 0.0;
        for (int k = 0; k < 3; ++k)
        {
            Class_Matrix_f32<1, 1> uk;
            Class_Matrix_f32<2, 1> xk;
            s.check(mpc.Get_Predicted_Input(k, uk) && mpc.Get_Predicted_State(k + 1, xk), "read sparse match");
            sparse_err = fmax(sparse_err, fabs((double) uk.Data[0] - mat[6 + k][dim]));
            sparse_err = fmax(sparse_err, fabs((double) xk.Data[0] - mat[2 * k + 0][dim]));
            sparse_err = fmax(sparse_err, fabs((double) xk.Data[1] - mat[2 * k + 1][dim]));
        }
        s.metric("condensed_vs_sparse_kkt_error", sparse_err, "var");
        s.check(sparse_err < 1.0e-6, "condensed MPC matches independent uncondensed sparse KKT oracle");
    }

    // 1c. 含 step=0 耦合、纯 x_0 约束、终端约束与动态法向量/右端项在线更新（零重分解）
    {
        constexpr int N = 4;
        const float a[4] = {1.0f, 0.1f, 0.0f, 0.95f};
        const float b[2] = {0.005f, 0.1f};
        const float q[4] = {3.0f, 0.0f, 0.0f, 0.5f};
        const float p[4] = {6.0f, 0.0f, 0.0f, 1.0f};
        const float r[1] = {0.2f};
        const float u_lo[1] = {-3.0f};
        const float u_hi[1] = {3.0f};

        Class_MPC_DAQP<2, 1, N, 16> mpc;
        s.check(mpc.Init(Make_Mat<2, 2>(a), Make_Mat<2, 1>(b),
                         Make_Mat<2, 2>(q), Make_Mat<1, 1>(r), Make_Mat<2, 2>(p),
                         Make_Vec<1>(u_lo), Make_Vec<1>(u_hi), 64, 1.0e-9, 1.0e-11, true),
                "init N=4 coupling MPC");

        // 逐步参考轨迹
        const float r0[2] = {0.2f, 0.4f};
        const float r1[2] = {0.4f, 0.3f};
        const float r2[2] = {0.6f, 0.2f};
        const float r3[2] = {0.8f, 0.0f};
        const Class_Matrix_f32<2, 1> refs[N] = {
            Make_Vec<2>(r0), Make_Vec<2>(r1), Make_Vec<2>(r2), Make_Vec<2>(r3)
        };
        s.check(mpc.Set_Ref_Trajectory(refs, N), "set ref trajectory");

        // step=0 耦合约束：x0[0] + 0.5*x0[1] + 0.2*u0 <= 0.5
        const float cx0[2] = {1.0f, 0.5f};
        const float cu0[1] = {0.2f};
        s.check(mpc.Set_Stage_Constraint(0, 0, Make_Vec<2>(cx0), Make_Vec<1>(cu0), -10.0f, 0.5f),
                "step=0 coupling constraint");
        // 终端等式约束：x_N[0] == 0.25（检验终端约束索引无偏移）
        const float cf[2] = {1.0f, 0.0f};
        s.check(mpc.Set_Terminal_Constraint(1, Make_Vec<2>(cf), 0.25f, 0.25f),
                "terminal equality constraint x_N[0] == 0.25");

        const float x0[2] = {0.1f, 0.2f};
        mpc.Set_Now(Make_Vec<2>(x0));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback() && mpc.Is_Converged(), "N=4 coupled MPC optimal");

        // 核对全部约束与稀疏动力学
        Class_Matrix_f32<1, 1> u0;
        Class_Matrix_f32<2, 1> xN;
        s.check(mpc.Get_Predicted_Input(0, u0) && mpc.Get_Predicted_State(N, xN), "read step 0 & terminal");
        const double lhs0 = (double) x0[0] + 0.5 * (double) x0[1] + 0.2 * (double) u0.Data[0];
        s.check(lhs0 <= 0.5 + 1.0e-6, "step=0 coupling constraint satisfied");
        s.check(fabs((double) xN.Data[0] - 0.25) < 1.0e-5, "terminal equality constraint x_N[0]=0.25 satisfied");

        // 纯 x_0 约束（c_u = 0）：可行与不可行两种情形（同步检验 M2 提前失败时迭代数清零）
        const float cx_pure[2] = {1.0f, 0.0f};
        const float cu_zero[1] = {0.0f};
        s.check(mpc.Set_Stage_Constraint(2, 0, Make_Vec<2>(cx_pure), Make_Vec<1>(cu_zero), 0.0f, 0.2f),
                "feasible pure x0 constraint");
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback() && mpc.Get_Iterations() > 0,
                "pure x0 feasible passes with nonzero iterations");
        s.check(mpc.Set_Constraint_Bounds(2, 0.5f, 1.0f), "tighten pure x0 to infeasible");
        s.check(!mpc.TIM_Calculate_PeriodElapsedCallback() &&
                mpc.Get_QP_Status() == QP_INFEASIBLE && mpc.Get_Iterations() == 0,
                "M2 infeasible pure x0 detected immediately and resets iterations to 0");
        s.check(mpc.Clear_Constraint(2), "clear pure x0 constraint");

        // M3. 状态盒同掩码更新、掩码切换、槽位容量不足保留旧配置与逐步输入盒更新
        const float x_lo_1[2] = {-5.0f, -5.0f};
        const float x_hi_1[2] = {5.0f, 5.0f};
        const float x_lo_2[2] = {-2.0f, -2.0f};
        const float x_hi_2[2] = {2.0f, 2.0f};
        s.check(mpc.Set_State_Bounds(Make_Vec<2>(x_lo_1), Make_Vec<2>(x_hi_1), 0x1), "M3 enable state box mask 0x1");
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "M3 solve with mask 0x1");
        s.check(mpc.Set_State_Bounds(Make_Vec<2>(x_lo_2), Make_Vec<2>(x_hi_2), 0x1), "M3 same-mask bound update");
        s.check(mpc.Set_State_Bounds(Make_Vec<2>(x_lo_2), Make_Vec<2>(x_hi_2), 0x3), "M3 switch mask to 0x3");
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "M3 solve with mask 0x3");
        // 占满剩余一般约束槽位以验证容量不足时拒绝并保留原状态盒配置
        Class_MPC_DAQP<2, 1, 4, 6> mpc_cap;
        s.check(mpc_cap.Init(Make_Mat<2, 2>(a), Make_Mat<2, 1>(b),
                             Make_Mat<2, 2>(q), Make_Mat<1, 1>(r), Make_Mat<2, 2>(p),
                             Make_Vec<1>(u_lo), Make_Vec<1>(u_hi)),
                "M3 init tight-slot MPC (6 slots, N=4)");
        s.check(mpc_cap.Set_State_Bounds(Make_Vec<2>(x_lo_2), Make_Vec<2>(x_hi_2), 0x1), "M3 mask 0x1 uses 4/6 slots");
        s.check(!mpc_cap.Set_State_Bounds(Make_Vec<2>(x_lo_2), Make_Vec<2>(x_hi_2), 0x3),
                "M3 mask 0x3 needing 8/6 slots rejected cleanly");
        mpc_cap.Set_Now(Make_Vec<2>(x0));
        s.check(mpc_cap.TIM_Calculate_PeriodElapsedCallback(), "M3 previous mask 0x1 preserved after slot rejection");

        // 逐步输入盒更新（限制第 0 步输入在 [-0.5, 0.5]，其余步保持 [-3, 3]）
        const float step0_lo[1] = {-0.5f};
        const float step0_hi[1] = {0.5f};
        s.check(mpc.Set_Input_Bounds_Step(0, Make_Vec<1>(step0_lo), Make_Vec<1>(step0_hi)),
                "M3 per-step input bounds step 0");
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "M3 solve with step-0 input clamp");
        Class_Matrix_f32<1, 1> u0_clamped;
        s.check(mpc.Get_Predicted_Input(0, u0_clamped) &&
                u0_clamped.Data[0] >= -0.5f && u0_clamped.Data[0] <= 0.5f,
                "M3 step-0 input respects per-step box");
        s.check(mpc.Set_Input_Bounds(Make_Vec<1>(u_lo), Make_Vec<1>(u_hi)), "M3 restore uniform input box");

        // 在线改参考、当前状态、状态盒、动态约束法向量和右端项，验证 Hessian 全程只分解一次
        const float new_cx[2] = {0.8f, 0.6f};
        s.check(mpc.Set_Stage_Constraint(0, 1, Make_Vec<2>(new_cx), Make_Vec<1>(cu0), -10.0f, 0.6f),
                "online replace constraint normal");
        s.check(mpc.Set_Constraint_Bounds(1, 0.15f, 0.35f), "online relax terminal RHS");
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve after dynamic normal & RHS updates");
        s.check(mpc.Get_Hessian_Factorizations() == 1, "zero H refactorization on dynamic normal/RHS/ref updates");
    }

    // 1c. N=1 解析对照、B4 发布 float 输入重认证反例、以及 N=8 大规模工作区初始化
    {
        Class_MPC_DAQP<1, 1, 1, 2> mpc1;
        const float one[1] = {1.0f};
        const float lo[1] = {-2.0f};
        const float hi[1] = {2.0f};
        s.check(mpc1.Init(Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                          Make_Mat<1, 1>(one), Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                          Make_Vec<1>(lo), Make_Vec<1>(hi)),
                "init N=1 MPC");
        const float x0[1] = {1.0f};
        mpc1.Set_Now(Make_Vec<1>(x0));
        s.check(mpc1.TIM_Calculate_PeriodElapsedCallback(), "solve N=1");
        // min 0.5*(1+u)^2 + 0.5*u^2 -> u = -0.5
        s.check(fabs((double) mpc1.Get_Out().Data[0] - (-0.5)) < 1.0e-6, "N=1 analytic optimum -0.5");

        // B4a: N=1, A=1, B=19, x0=89, u in [-100,100], x1 in [-100,0]
        // (float)(-89/19) 重递推 89 + 19*u_f = +4.29e-6 > 1e-7，必须拒绝发布并清除预测有效标志
        const float b19[1] = {19.0f};
        const float lo100[1] = {-100.0f};
        const float hi100[1] = {100.0f};
        const float x_hi0[1] = {0.0f};
        const float x89[1] = {89.0f};
        s.check(mpc1.Init(Make_Mat<1, 1>(one), Make_Mat<1, 1>(b19),
                          Make_Mat<1, 1>(one), Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                          Make_Vec<1>(lo100), Make_Vec<1>(hi100)) &&
                mpc1.Set_State_Bounds(Make_Vec<1>(lo100), Make_Vec<1>(x_hi0)),
                "B4a init float-rounding re-certification counterexample");
        mpc1.Set_Now(Make_Vec<1>(x89));
        Class_Matrix_f32<1, 1> bad_pred;
        s.check(!mpc1.TIM_Calculate_PeriodElapsedCallback() &&
                mpc1.Get_QP_Status() == QP_NUMERICAL_FAILURE &&
                !mpc1.Is_Converged() && !mpc1.Get_Predicted_State(1, bad_pred),
                "B4a rejects float-rounded input that violates hard state bound beyond Primal_Tol");

        // B4b: A=2, B=0, X_Now=FLT_MAX -> 预测状态溢出 float 范围必须拒绝，绝不发布 Inf
        const float a2[1] = {2.0f};
        const float b0[1] = {0.0f};
        const float x_max_f[1] = {FLT_MAX};
        s.check(mpc1.Init(Make_Mat<1, 1>(a2), Make_Mat<1, 1>(b0),
                          Make_Mat<1, 1>(one), Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                          Make_Vec<1>(lo), Make_Vec<1>(hi)),
                "B4b init float-overflow state counterexample");
        mpc1.Set_Now(Make_Vec<1>(x_max_f));
        s.check(!mpc1.TIM_Calculate_PeriodElapsedCallback() &&
                mpc1.Get_QP_Status() == QP_NUMERICAL_FAILURE &&
                !mpc1.Is_Converged() && !mpc1.Get_Predicted_State(1, bad_pred),
                "B4b rejects predicted state overflow above FLT_MAX");

        // B6. 编译期栈初始化开关核查
        static_assert(!Class_MPC_DAQP<6, 4, 8, 64>::ALLOW_STACK_INIT, "<6,4,8,64> must require external workspace");
        static_assert(Class_MPC_DAQP<2, 1, 6, 20>::ALLOW_STACK_INIT, "<2,1,6,20> allows stack convenience Init");

        static Class_MPC_DAQP<6, 4, 8, 64> mpc_large;
        static Class_MPC_DAQP<6, 4, 8, 64>::Struct_Init_Workspace ws_large;
        float a6[36] = {};
        float b64[24] = {};
        float q6[36] = {};
        float r4[16] = {};
        for (int i = 0; i < 6; ++i)
        {
            a6[i * 6 + i] = 0.95f;
            q6[i * 6 + i] = 2.0f;
        }
        for (int i = 0; i < 4; ++i)
        {
            b64[i * 4 + i] = 0.1f;
            r4[i * 4 + i] = 0.5f;
        }
        b64[4 * 4 + 0] = 0.05f;
        b64[5 * 4 + 1] = 0.05f;
        const float u4_lo[4] = {-2.0f, -2.0f, -2.0f, -2.0f};
        const float u4_hi[4] = {2.0f, 2.0f, 2.0f, 2.0f};
        const float x6_lo[6] = {-1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f};
        const float x6_hi[6] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};
        s.check(mpc_large.Init(Make_Mat<6, 6>(a6), Make_Mat<6, 4>(b64),
                               Make_Mat<6, 6>(q6), Make_Mat<4, 4>(r4), Make_Mat<6, 6>(q6),
                               Make_Vec<4>(u4_lo), Make_Vec<4>(u4_hi), ws_large),
                "init max-scale <6,4,8,64> with external workspace");
        s.check(mpc_large.Set_State_Bounds(Make_Vec<6>(x6_lo), Make_Vec<6>(x6_hi)), "set 48 state box rows");
        const float x6_now[6] = {0.5f, -0.4f, 0.3f, -0.2f, 0.1f, -0.1f};
        mpc_large.Set_Now(Make_Vec<6>(x6_now));
        s.check(mpc_large.TIM_Calculate_PeriodElapsedCallback() && mpc_large.Is_Converged(),
                "solve max-scale <6,4,8,64> MPC");
        s.metric("mpc_daqp_6_4_8_64_sizeof_bytes", (double) sizeof(mpc_large), "B");
    }
}

// 2. RM 哨兵/步兵动态半空间安全走廊短时域闭环 + 10000 样本长尾耗时与迭代分布统计。
static void Case_Corridor_Closed_Loop_And_10k_Tail()
{
    bench::Suite &s = *Current_Suite;

    // 4 状态 (px, py, vx, vy), 2 输入 (ax, ay), N = 6 (12 决策变量), 斜向半空间避障走廊
    constexpr float dt = 0.05f;
    constexpr int N = 6;
    const float a[16] = {
        1.0f, 0.0f, dt,   0.0f,
        0.0f, 1.0f, 0.0f, dt,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float b[8] = {
        0.5f * dt * dt, 0.0f,
        0.0f,           0.5f * dt * dt,
        dt,             0.0f,
        0.0f,           dt
    };
    const float q[16] = {
        10.0f, 0.0f,  0.0f, 0.0f,
        0.0f,  10.0f, 0.0f, 0.0f,
        0.0f,  0.0f,  1.5f, 0.0f,
        0.0f,  0.0f,  0.0f, 1.5f
    };
    const float r[4] = {0.2f, 0.0f, 0.0f, 0.2f};
    const float u_lo[2] = {-3.0f, -3.0f};
    const float u_hi[2] = {3.0f, 3.0f};
    const float x_lo[4] = {-3.0f, -3.0f, -2.0f, -2.0f};
    const float x_hi[4] = {3.0f, 3.0f, 2.0f, 2.0f};

    static Class_MPC_DAQP<4, 2, N, 36> mpc;
    static Class_MPC_DAQP<4, 2, N, 36>::Struct_Init_Workspace ws;
    s.check(mpc.Init(Make_Mat<4, 4>(a), Make_Mat<4, 2>(b),
                     Make_Mat<4, 4>(q), Make_Mat<2, 2>(r), Make_Mat<4, 4>(q),
                     Make_Vec<2>(u_lo), Make_Vec<2>(u_hi), ws, 64, 1.0e-7, 1.0e-9, true),
            "init corridor DAQP MPC");
    // 只约束速度分量 (vx, vy -> mask 0xC)，占用 12 槽
    s.check(mpc.Set_State_Bounds(Make_Vec<4>(x_lo), Make_Vec<4>(x_hi), 0xC), "velocity state box");

    // 施加斜向半空间安全走廊：px + py <= 1.2（对 k=1..N）
    const float c_corridor[4] = {1.0f, 1.0f, 0.0f, 0.0f};
    const float c_zero_u[2] = {0.0f, 0.0f};
    for (int step = 1; step < N; ++step)
    {
        s.check(mpc.Set_Stage_Constraint(step - 1, step, Make_Vec<4>(c_corridor),
                                         Make_Vec<2>(c_zero_u), -10.0f, 1.2f),
                "corridor stage half-space");
    }
    s.check(mpc.Set_Terminal_Constraint(N - 1, Make_Vec<4>(c_corridor), -10.0f, 1.2f),
            "corridor terminal half-space");

    // 目标设在走廊外 (1.5, 1.5)，应贴着 px + py == 1.2 精准收敛到 (0.6, 0.6)
    const float ref[4] = {1.5f, 1.5f, 0.0f, 0.0f};
    mpc.Set_Ref(Make_Vec<4>(ref));
    float x[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    double max_corridor_viol = 0.0;
    for (int k = 0; k < 100; ++k)
    {
        mpc.Set_Now(Make_Vec<4>(x));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback() && mpc.Is_Converged(), "corridor step optimal");
        const Class_Matrix_f32<2, 1> u = mpc.Get_Out();
        x[0] += dt * x[2] + 0.5f * dt * dt * u.Data[0];
        x[1] += dt * x[3] + 0.5f * dt * dt * u.Data[1];
        x[2] += dt * u.Data[0];
        x[3] += dt * u.Data[1];
        max_corridor_viol = fmax(max_corridor_viol, (double) x[0] + (double) x[1] - 1.2);
    }
    const double target_err = hypot((double) x[0] - 0.6, (double) x[1] - 0.6);
    s.metric("corridor_closed_loop_max_violation", max_corridor_viol, "m");
    s.metric("corridor_closed_loop_boundary_err", target_err, "m");
    s.check(max_corridor_viol < 1.0e-5 && target_err < 0.01,
            "corridor MPC hugs oblique boundary with zero violation and settles at (0.6, 0.6)");

    // 10000 样本随机初态长尾分布
    constexpr int samples = 10000;
    std::vector<double> times_us;
    std::vector<uint32_t> iters;
    times_us.reserve(samples);
    iters.reserve(samples);
    uint32_t rng = 0xCAFEBABEU;
    int solved = 0;
    for (int i = 0; i < samples; ++i)
    {
        const float px = Uniform_Range(rng, -1.0f, 0.4f);
        const float py = Uniform_Range(rng, -1.0f, 0.4f);
        const float vx = Uniform_Range(rng, -0.5f, 0.5f);
        const float vy = Uniform_Range(rng, -0.5f, 0.5f);
        const float x_now[4] = {px, py, vx, vy};
        mpc.Set_Now(Make_Vec<4>(x_now));
        const bench::Clock::time_point t0 = bench::Clock::now();
        const bool ok = mpc.TIM_Calculate_PeriodElapsedCallback();
        const double dt_us = std::chrono::duration<double, std::micro>(bench::Clock::now() - t0).count();
        if (ok)
        {
            ++solved;
        }
        times_us.push_back(dt_us);
        iters.push_back(mpc.Get_Iterations());
    }
    std::sort(times_us.begin(), times_us.end());
    std::sort(iters.begin(), iters.end());
    s.metric("mpc_daqp_10k_p50_us", times_us[samples / 2], "us");
    s.metric("mpc_daqp_10k_p99_us", times_us[(samples * 99) / 100], "us");
    s.metric("mpc_daqp_10k_max_us", times_us[samples - 1], "us");
    s.metric("mpc_daqp_10k_max_iters", (double) iters[samples - 1], "iter");
    s.check(solved == samples, "all 10k feasible corridor states solved optimally");
}

struct Timing_MPC_DAQP_Step
{
    Class_MPC_DAQP<4, 2, 6, 36> *Mpc;
    float operator()(int i) const
    {
        const float x[4] = {
            0.005f * (float) (i % 80) - 0.2f,
            0.005f * (float) ((i * 3) % 80) - 0.2f,
            0.1f, -0.1f
        };
        Mpc->Set_Now(Make_Vec<4>(x));
        Mpc->TIM_Calculate_PeriodElapsedCallback();
        return Mpc->Get_Out().Data[0];
    }
};

} // namespace

int main(int argc, char **argv)
{
    bench::Suite suite("test_mpc_daqp");
    Current_Suite = &suite;

    suite.run("MPC", "daqp_condensed_oracle_and_admm_crosscheck", Case_Condensed_Oracle_And_CrossCheck_With_ADMM);
    suite.run("MPC", "daqp_corridor_closed_loop_and_10k_tail", Case_Corridor_Closed_Loop_And_10k_Tail);

    static Class_MPC_DAQP<4, 2, 6, 36> timing_mpc;
    static Class_MPC_DAQP<4, 2, 6, 36>::Struct_Init_Workspace timing_ws;
    constexpr float dt = 0.05f;
    const float a[16] = {1.0f, 0.0f, dt, 0.0f, 0.0f, 1.0f, 0.0f, dt, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const float b[8] = {0.5f * dt * dt, 0.0f, 0.0f, 0.5f * dt * dt, dt, 0.0f, 0.0f, dt};
    const float q[16] = {10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1.5f};
    const float r[4] = {0.2f, 0.0f, 0.0f, 0.2f};
    const float u_lo[2] = {-3.0f, -3.0f};
    const float u_hi[2] = {3.0f, 3.0f};
    const float x_lo[4] = {-3.0f, -3.0f, -2.0f, -2.0f};
    const float x_hi[4] = {3.0f, 3.0f, 2.0f, 2.0f};
    const float c_corridor[4] = {1.0f, 1.0f, 0.0f, 0.0f};
    const float c_zero_u[2] = {0.0f, 0.0f};
    const float ref[4] = {1.5f, 1.5f, 0.0f, 0.0f};
    timing_mpc.Init(Make_Mat<4, 4>(a), Make_Mat<4, 2>(b),
                    Make_Mat<4, 4>(q), Make_Mat<2, 2>(r), Make_Mat<4, 4>(q),
                    Make_Vec<2>(u_lo), Make_Vec<2>(u_hi), timing_ws, 64, 1.0e-7, 1.0e-9, true);
    timing_mpc.Set_State_Bounds(Make_Vec<4>(x_lo), Make_Vec<4>(x_hi), 0xC);
    for (int step = 1; step < 6; ++step)
    {
        timing_mpc.Set_Stage_Constraint(step - 1, step, Make_Vec<4>(c_corridor),
                                        Make_Vec<2>(c_zero_u), -10.0f, 1.2f);
    }
    timing_mpc.Set_Terminal_Constraint(5, Make_Vec<4>(c_corridor), -10.0f, 1.2f);
    timing_mpc.Set_Ref(Make_Vec<4>(ref));
    Timing_MPC_DAQP_Step bench_step;
    bench_step.Mpc = &timing_mpc;
    suite.timing("MPC", "daqp_4state_2input_6step_corridor", 10000, bench_step);

    return suite.finish(argc, argv);
}
