#include "alg_mpc.h"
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

// 1. 单步解析投影 oracle：A=0, B=I, Q=0, P=R=I, x_ref=2*v => min ||u - v||^2。
static void Case_Single_Step_Analytic_Cones()
{
    bench::Suite &s = *Current_Suite;

    // 1a. 二维单位圆：v = (3, 4) -> (0.6, 0.8)
    {
        Class_MPC<2, 2, 1> mpc;
        const float z22[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        const float i22[4] = {1.0f, 0.0f, 0.0f, 1.0f};
        const float lo[2] = {-10.0f, -10.0f};
        const float hi[2] = {10.0f, 10.0f};
        s.check(mpc.Init(Make_Mat<2, 2>(z22), Make_Mat<2, 2>(i22),
                         Make_Mat<2, 2>(z22), Make_Mat<2, 2>(i22), Make_Mat<2, 2>(i22),
                         Make_Vec<2>(lo), Make_Vec<2>(hi), 1.0f, 32, 1.0e-5f, false),
                "init 2D unit ball MPC");
        s.check(mpc.Set_Input_Ball(Class_MPC<2, 2, 1>::ALL_CONTROLS, 1.0f), "set unit ball");
        const float ref[2] = {6.0f, 8.0f};
        mpc.Set_Ref(Make_Vec<2>(ref));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve 2D ball");
        const Class_Matrix_f32<2, 1> u = mpc.Get_Out();
        const double err_ball = fmax(fabs((double) u.Data[0] - 0.6), fabs((double) u.Data[1] - 0.8));
        s.metric("single_step_2d_ball_error", err_ball, "control");
        s.check(err_ball < 1.0e-4 && hypot((double) u.Data[0], (double) u.Data[1]) <= 1.0 + 1.0e-6,
                "2D unit circle analytic projection matches (0.6, 0.8)");

        // 1b. 球与盒交集：v=(2, 2), r=1, u_x<=0.5 -> (0.5, sqrt(0.75))
        const float hi_box[2] = {0.5f, 10.0f};
        s.check(mpc.Set_Input_Bounds(Make_Vec<2>(lo), Make_Vec<2>(hi_box)), "tighten u_x <= 0.5");
        const float ref2[2] = {4.0f, 4.0f};
        mpc.Set_Ref(Make_Vec<2>(ref2));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve ball intersect box");
        const Class_Matrix_f32<2, 1> ub = mpc.Get_Out();
        const double expected_y = sqrt(0.75);
        const double err_inter = fmax(fabs((double) ub.Data[0] - 0.5),
                                      fabs((double) ub.Data[1] - expected_y));
        const double norm_ub = hypot((double) ub.Data[0], (double) ub.Data[1]);
        s.metric("ball_box_intersection_error", err_inter, "control");
        s.check(ub.Data[0] <= 0.5f && norm_ub <= 1.0 + 1.0e-7,
                "strict hard-constraint certification for ball intersect box");
        s.check(err_inter < 5.0e-3, "ball intersect box approaches analytic optimum");
    }

    // 1c. 三维标准 SOC (mu=1) 与非单位摩擦锥 (mu=0.5) 与极锥区
    {
        Class_MPC<3, 3, 1> mpc;
        Class_MPC<3, 3, 1>::Struct_Init_Workspace ws;
        const float z33[9] = {};
        const float i33[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
        const float lo[3] = {-10.0f, -10.0f, -10.0f};
        const float hi[3] = {10.0f, 10.0f, 10.0f};
        s.check(mpc.Init(Make_Mat<3, 3>(z33), Make_Mat<3, 3>(i33),
                         Make_Mat<3, 3>(z33), Make_Mat<3, 3>(i33), Make_Mat<3, 3>(i33),
                         Make_Vec<3>(lo), Make_Vec<3>(hi), ws, 1.0f, 32, 1.0e-5f, false),
                "init 3D SOC MPC with workspace");

        // 标准 SOC: v=(3, 4, 1), mu=1 -> (1.8, 2.4, 3.0)
        s.check(mpc.Set_Input_Friction_Cone(0x3, 2, 1.0f), "set unit SOC");
        const float ref_soc[3] = {6.0f, 8.0f, 2.0f};
        mpc.Set_Ref(Make_Vec<3>(ref_soc));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve unit SOC");
        const Class_Matrix_f32<3, 1> u1 = mpc.Get_Out();
        const double err_soc = fmax(fabs((double) u1.Data[0] - 1.8),
                                    fmax(fabs((double) u1.Data[1] - 2.4),
                                         fabs((double) u1.Data[2] - 3.0)));
        s.metric("single_step_unit_soc_error", err_soc, "control");
        s.check(err_soc < 5.0e-4, "unit SOC matches (1.8, 2.4, 3.0)");

        // 极锥区域: v=(1, 0, -2), mu=1 -> (0, 0, 0)
        const float ref_polar[3] = {2.0f, 0.0f, -4.0f};
        mpc.Set_Ref(Make_Vec<3>(ref_polar));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve polar cone");
        const Class_Matrix_f32<3, 1> up = mpc.Get_Out();
        const double err_polar = fmax(fabs((double) up.Data[0]),
                                      fmax(fabs((double) up.Data[1]), fabs((double) up.Data[2])));
        s.check(err_polar < 5.0e-4, "polar cone projects to zero");

        // 非单位摩擦锥: mu=0.5, v=(2, 0, 0) -> t*=(0.5*2+0)/(1+0.25)=0.8, v*=(0.4, 0, 0.8)
        s.check(mpc.Set_Input_Friction_Cone(0x3, 2, 0.5f), "set mu=0.5 friction cone");
        const float ref_mu[3] = {4.0f, 0.0f, 0.0f};
        mpc.Set_Ref(Make_Vec<3>(ref_mu));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve non-unit friction cone");
        const Class_Matrix_f32<3, 1> um = mpc.Get_Out();
        const double err_mu = fmax(fabs((double) um.Data[0] - 0.4),
                                   fmax(fabs((double) um.Data[1]),
                                        fabs((double) um.Data[2] - 0.8)));
        s.metric("single_step_friction_cone_mu05_error", err_mu, "control");
        s.check(err_mu < 5.0e-4 && hypot((double) um.Data[0], (double) um.Data[1]) <= 0.5 * (double) um.Data[2] + 1.0e-6,
                "mu=0.5 friction cone matches exact Euclidean projection (0.4, 0, 0.8)");

        // 退化情况：mu=0（纯法向非负）与 r=0（全零）
        s.check(mpc.Set_Input_Friction_Cone(0x3, 2, 0.0f), "set mu=0 degenerate cone");
        const float ref_deg[3] = {2.0f, -3.0f, 4.0f};
        mpc.Set_Ref(Make_Vec<3>(ref_deg));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve mu=0");
        const Class_Matrix_f32<3, 1> u0 = mpc.Get_Out();
        s.check(u0.Is_Finite() && fabs((double) u0.Data[0]) < 1.0e-5 &&
                    fabs((double) u0.Data[1]) < 1.0e-5 && fabs((double) u0.Data[2] - 2.0) < 1.0e-3,
                "mu=0 zeroes tangent and keeps non-negative normal");

        s.check(mpc.Set_Input_Ball(0x3, 0.0f), "set r=0 degenerate ball");
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solve r=0");
        const Class_Matrix_f32<3, 1> uz = mpc.Get_Out();
        s.check(uz.Is_Finite() && uz.Data[0] == 0.0f && uz.Data[1] == 0.0f, "r=0 zeroes masked inputs");
    }
}

// 2. 盒与锥空交集拒绝、非有效重配保留旧配置、以及 1 步迭代硬约束认证。
static void Case_Empty_Intersection_And_One_Iter_Certification()
{
    bench::Suite &s = *Current_Suite;

    Class_MPC<3, 3, 4> mpc;
    Class_MPC<3, 3, 4>::Struct_Init_Workspace ws;
    const float a[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const float b[9] = {0.1f, 0.0f, 0.0f, 0.0f, 0.1f, 0.0f, 0.0f, 0.0f, 0.1f};
    const float q[9] = {2.0f, 0.0f, 0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.0f, 2.0f};
    const float r[9] = {0.2f, 0.0f, 0.0f, 0.0f, 0.2f, 0.0f, 0.0f, 0.0f, 0.2f};
    const float lo[3] = {2.0f, 2.0f, -5.0f};
    const float hi[3] = {4.0f, 4.0f, -1.0f};

    s.check(mpc.Init(Make_Mat<3, 3>(a), Make_Mat<3, 3>(b),
                     Make_Mat<3, 3>(q), Make_Mat<3, 3>(r), Make_Mat<3, 3>(q),
                     Make_Vec<3>(lo), Make_Vec<3>(hi), ws, 1.0f, 1, 1.0e-4f, false),
            "init 3D MPC with max_iterations=1");
    // 球 r=1 与 [2,4]x[2,4] 空交集；法向 [-5,-1] 与 t>=0 空交集
    s.check(!mpc.Set_Input_Ball(0x3, 1.0f), "empty ball-box intersection rejected");
    s.check(!mpc.Set_Input_Friction_Cone(0x3, 2, 0.5f), "empty friction-cone intersection rejected");
    s.check(!mpc.Set_Input_Friction_Cone(0x7, 2, 0.5f), "tangent mask overlapping normal rejected");
    s.check(!mpc.Set_Input_Ball(0x8, 1.0f), "out-of-range mask rejected");

    // 调整为有交集后启用摩擦锥，即使只给 1 步 ADMM，输出和全部预测步仍须严格满足所有硬约束
    const float lo_ok[3] = {-3.0f, -3.0f, 0.5f};
    const float hi_ok[3] = {3.0f, 3.0f, 4.0f};
    s.check(mpc.Set_Input_Bounds(Make_Vec<3>(lo_ok), Make_Vec<3>(hi_ok)), "valid box");
    s.check(mpc.Set_Input_Friction_Cone(0x3, 2, 0.5f), "valid friction cone");

    const float x0[3] = {2.0f, -2.5f, 1.0f};
    mpc.Set_Now(Make_Vec<3>(x0));
    s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "1-iter solve still certifies hard constraints");
    s.check(mpc.Get_Iterations() == 1, "honors max_iterations=1");

    Class_Matrix_f32<3, 1> prev_x = Make_Vec<3>(x0);
    for (int step = 0; step < 4; ++step)
    {
        Class_Matrix_f32<3, 1> u_step;
        Class_Matrix_f32<3, 1> x_step;
        s.check(mpc.Get_Predicted_Input(step, u_step), "read predicted input");
        s.check(mpc.Get_Predicted_State(step + 1, x_step), "read predicted state");
        for (int i = 0; i < 3; ++i)
        {
            s.check(u_step.Data[i] >= lo_ok[i] && u_step.Data[i] <= hi_ok[i], "input in box");
        }
        const double tang = hypot((double) u_step.Data[0], (double) u_step.Data[1]);
        s.check(u_step.Data[2] >= 0.0f && tang <= 0.5 * (double) u_step.Data[2] + 1.0e-7,
                "predicted input strictly satisfies friction cone");
        const Class_Matrix_f32<3, 1> expected_x = Make_Mat<3, 3>(a) * prev_x + Make_Mat<3, 3>(b) * u_step;
        for (int i = 0; i < 3; ++i)
        {
            s.check(fabs((double) x_step.Data[i] - (double) expected_x.Data[i]) < 1.0e-5,
                    "predicted state matches rollout of predicted input");
        }
        prev_x = x_step;
    }

    // 运行期尝试将输入盒改到与当前激活锥无交集 -> Set_Input_Bounds 必须拒绝并保留旧配置
    s.check(!mpc.Set_Input_Bounds(Make_Vec<3>(lo), Make_Vec<3>(hi)),
            "shift box to empty cone intersection rejected while preserving old bounds");
    s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "preserved box still solves cleanly");

    // 注入 NaN 状态失败后，Prediction_Valid 必须被清除（Get_Predicted_Input / Get_Predicted_State 返回 false）
    const float x_nan[3] = {NAN, 0.0f, 0.0f};
    mpc.Set_Now(Make_Vec<3>(x_nan));
    s.check(!mpc.TIM_Calculate_PeriodElapsedCallback(), "NaN state fails cleanly");
    Class_Matrix_f32<3, 1> dummy_u;
    Class_Matrix_f32<3, 1> dummy_x;
    s.check(!mpc.Get_Predicted_Input(0, dummy_u) && !mpc.Get_Predicted_State(1, dummy_x),
            "failure clears prediction validity");

    // 重配失败保留旧配置（例如奇异 R）
    const float bad_r[9] = {};
    s.check(!mpc.Init(Make_Mat<3, 3>(a), Make_Mat<3, 3>(b),
                      Make_Mat<3, 3>(q), Make_Mat<3, 3>(bad_r), Make_Mat<3, 3>(q),
                      Make_Vec<3>(lo_ok), Make_Vec<3>(hi_ok), ws),
            "singular R reconfiguration rejected");
    mpc.Set_Now(Make_Vec<3>(x0));
    s.check(mpc.Set_Input_Bounds(Make_Vec<3>(lo_ok), Make_Vec<3>(hi_ok)), "old config still valid after failed reinit");
    s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "old config still solves");

    // B5. 摩擦锥默认锚点取最近零点：零参考下未求解、1 步冷启动、NaN 失败均不产生最大法向力偏置
    {
        Class_MPC<3, 3, 1> mpc_b5;
        Class_MPC<3, 3, 1>::Struct_Init_Workspace ws_b5;
        const float zero_a[9] = {};
        const float eye3[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
        const float lo_b5[3] = {-10.0f, -10.0f, 0.0f};
        const float hi_b5[3] = {10.0f, 10.0f, 100.0f};
        s.check(mpc_b5.Init(Make_Mat<3, 3>(zero_a), Make_Mat<3, 3>(eye3),
                            Make_Mat<3, 3>(eye3), Make_Mat<3, 3>(eye3), Make_Mat<3, 3>(eye3),
                            Make_Vec<3>(lo_b5), Make_Vec<3>(hi_b5), ws_b5, 1.0f, 1, 1.0e-4f, false),
                "B5 init 1-iter friction cone MPC");
        s.check(mpc_b5.Set_Input_Friction_Cone(0x3, 2, 0.5f), "B5 set friction cone");
        s.check(fabsf(mpc_b5.Get_Out().Data[2]) < 1.0e-6f, "B5 pre-solve default normal force is 0, not 100");
        s.check(mpc_b5.TIM_Calculate_PeriodElapsedCallback() && fabsf(mpc_b5.Get_Out().Data[2]) < 1.0e-6f,
                "B5 1-iter zero-ref cold-start normal force is 0, not 33.33");
        const float nan3[3] = {NAN, 0.0f, 0.0f};
        mpc_b5.Set_Now(Make_Vec<3>(nan3));
        s.check(!mpc_b5.TIM_Calculate_PeriodElapsedCallback() && fabsf(mpc_b5.Get_Out().Data[2]) < 1.0e-6f,
                "B5 NaN failure fallback normal force is 0, not 100");

        // 非零切向盒 [2, 10]x[0, 10] 与法向 [0, 100]、mu=0.5 -> 最近零点法向力为 ||v0||/mu = 4.0，而非 100
        const float lo_shift[3] = {2.0f, 0.0f, 0.0f};
        const float hi_shift[3] = {10.0f, 10.0f, 100.0f};
        s.check(mpc_b5.Set_Input_Bounds(Make_Vec<3>(lo_shift), Make_Vec<3>(hi_shift)), "B5 shifted tangential box");
        s.check(fabsf(mpc_b5.Get_Out().Data[0] - 2.0f) < 1.0e-6f &&
                    fabsf(mpc_b5.Get_Out().Data[2] - 4.0f) < 1.0e-5f,
                "B5 shifted tangential box uses minimum feasible normal force 4.0");
    }

    // M1. 非活动球约束与纯盒在双分裂 ADMM 下保持一致的合并对偶残差收敛判据
    {
        Class_MPC<1, 1, 1> mpc_box;
        Class_MPC<1, 1, 1> mpc_ball;
        const float one[1] = {1.0f};
        const float lo1[1] = {-2.0f};
        const float hi1[1] = {2.0f};
        const float ref1[1] = {0.0054f};
        s.check(mpc_box.Init(Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                             Make_Mat<1, 1>(one), Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                             Make_Vec<1>(lo1), Make_Vec<1>(hi1), 1.0f, 1, 1.0e-3f, false),
                "M1 init pure box");
        s.check(mpc_ball.Init(Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                              Make_Mat<1, 1>(one), Make_Mat<1, 1>(one), Make_Mat<1, 1>(one),
                              Make_Vec<1>(lo1), Make_Vec<1>(hi1), 1.0f, 1, 1.0e-3f, false) &&
                mpc_ball.Set_Input_Ball(0x1, 1.0f),
                "M1 init inactive ball");
        mpc_box.Set_Ref(Make_Vec<1>(ref1));
        mpc_ball.Set_Ref(Make_Vec<1>(ref1));
        s.check(mpc_box.TIM_Calculate_PeriodElapsedCallback() && mpc_ball.TIM_Calculate_PeriodElapsedCallback(),
                "M1 both run 1 iter");
        s.check(!mpc_box.Is_Converged() && !mpc_ball.Is_Converged(),
                "M1 inactive ball does not falsely converge ahead of pure box");
    }

    // M3. 状态盒 + 摩擦锥同时启用 + 历史计划左移回退验证
    {
        Class_MPC<3, 3, 4> mpc_sc;
        Class_MPC<3, 3, 4>::Struct_Init_Workspace ws_sc;
        const float lo_sc[3] = {-3.0f, -3.0f, 0.0f};
        const float hi_sc[3] = {3.0f, 3.0f, 4.0f};
        s.check(mpc_sc.Init(Make_Mat<3, 3>(a), Make_Mat<3, 3>(b),
                            Make_Mat<3, 3>(q), Make_Mat<3, 3>(r), Make_Mat<3, 3>(q),
                            Make_Vec<3>(lo_sc), Make_Vec<3>(hi_sc), ws_sc, 1.0f, 24, 1.0e-4f, true),
                "M3 init state-box + friction-cone MPC");
        const float x_lo[3] = {-2.2f, -2.6f, -2.0f};
        const float x_hi[3] = {2.2f, 2.6f, 2.0f};
        s.check(mpc_sc.Set_State_Bounds(Make_Vec<3>(x_lo), Make_Vec<3>(x_hi), 0x7) &&
                mpc_sc.Set_Input_Friction_Cone(0x3, 2, 0.5f),
                "M3 enable state box and friction cone together");
        const float x_init[3] = {2.1f, -2.5f, 1.8f};
        mpc_sc.Set_Now(Make_Vec<3>(x_init));
        s.check(mpc_sc.TIM_Calculate_PeriodElapsedCallback(), "M3 solve state-box + friction-cone");
        for (int step = 0; step < 4; ++step)
        {
            Class_Matrix_f32<3, 1> u_s, x_s;
            s.check(mpc_sc.Get_Predicted_Input(step, u_s) && mpc_sc.Get_Predicted_State(step + 1, x_s),
                    "M3 read state-box + friction-cone plan");
            for (int i = 0; i < 3; ++i)
            {
                s.check(u_s.Data[i] >= lo_sc[i] && u_s.Data[i] <= hi_sc[i], "M3 input box");
                s.check(x_s.Data[i] >= x_lo[i] && x_s.Data[i] <= x_hi[i], "M3 state box");
            }
            const double tang = hypot((double) u_s.Data[0], (double) u_s.Data[1]);
            s.check(u_s.Data[2] >= 0.0f && tang <= 0.5 * (double) u_s.Data[2] + 1.0e-7,
                    "M3 friction cone strictly satisfied with state box");
        }
        // 推进到已认证预测步并切换大幅越界参考，验证递归可行性与历史计划回退均保持硬约束不失约
        Class_Matrix_f32<3, 1> x_next_step;
        s.check(mpc_sc.Get_Predicted_State(1, x_next_step), "M3 read step-1 state");
        mpc_sc.Set_Now(x_next_step);
        const float big_ref[3] = {10.0f, -10.0f, 10.0f};
        mpc_sc.Set_Ref(Make_Vec<3>(big_ref));
        s.check(mpc_sc.TIM_Calculate_PeriodElapsedCallback(), "M3 recursive feasibility from shifted plan");
        for (int step = 0; step < 4; ++step)
        {
            Class_Matrix_f32<3, 1> u_s, x_s;
            s.check(mpc_sc.Get_Predicted_Input(step, u_s) && mpc_sc.Get_Predicted_State(step + 1, x_s),
                    "M3 read shifted-plan certified output");
            for (int i = 0; i < 3; ++i)
            {
                s.check(u_s.Data[i] >= lo_sc[i] && u_s.Data[i] <= hi_sc[i], "M3 shifted input box");
                s.check(x_s.Data[i] >= x_lo[i] && x_s.Data[i] <= x_hi[i], "M3 shifted state box");
            }
            const double tang = hypot((double) u_s.Data[0], (double) u_s.Data[1]);
            s.check(u_s.Data[2] >= 0.0f && tang <= 0.5 * (double) u_s.Data[2] + 1.0e-7,
                    "M3 shifted friction cone satisfied");
        }
    }

    // B6. 编译期栈初始化开关核查
    static_assert(!Class_MPC<6, 4, 25>::ALLOW_STACK_INIT, "<6,4,25> must require external workspace");
    static_assert(Class_MPC<4, 2, 12>::ALLOW_STACK_INIT, "<4,2,12> allows stack convenience Init");
}

// 3. 四维非对角权重 R 对照独立双精度有限时域 Riccati 解析解（验证 4x4 Cholesky）。
static void Case_Four_Input_NonDiagonal_Riccati_Oracle()
{
    bench::Suite &s = *Current_Suite;

    constexpr int n = 4;
    constexpr int m = 4;
    constexpr int N = 6;
    const float a_f[16] = {
        0.95f, 0.05f, 0.0f,  0.0f,
        0.0f,  0.90f, 0.04f, 0.0f,
        0.0f,  0.0f,  0.92f, 0.05f,
        -0.02f, 0.0f, 0.0f,  0.88f
    };
    const float b_f[16] = {
        0.10f, 0.02f, 0.0f,  0.0f,
        0.01f, 0.12f, 0.02f, 0.0f,
        0.0f,  0.01f, 0.11f, 0.02f,
        0.0f,  0.0f,  0.01f, 0.09f
    };
    const float q_f[16] = {
        4.0f, 0.3f, 0.0f, 0.0f,
        0.3f, 3.0f, 0.2f, 0.0f,
        0.0f, 0.2f, 2.5f, 0.1f,
        0.0f, 0.0f, 0.1f, 2.0f
    };
    const float r_f[16] = {
        0.8f,  0.15f, 0.05f, 0.0f,
        0.15f, 0.7f,  0.10f, 0.04f,
        0.05f, 0.10f, 0.6f,  0.08f,
        0.0f,  0.04f, 0.08f, 0.5f
    };
    const float lo[4] = {-50.0f, -50.0f, -50.0f, -50.0f};
    const float hi[4] = {50.0f, 50.0f, 50.0f, 50.0f};

    static Class_MPC<n, m, N> mpc;
    static Class_MPC<n, m, N>::Struct_Init_Workspace ws;
    s.check(mpc.Init(Make_Mat<n, n>(a_f), Make_Mat<n, m>(b_f),
                     Make_Mat<n, n>(q_f), Make_Mat<m, m>(r_f), Make_Mat<n, n>(q_f),
                     Make_Vec<m>(lo), Make_Vec<m>(hi), ws, 0.2f, 32, 1.0e-6f, false),
            "init 4-input non-diagonal R MPC");

    // 独立双精度有限时域 Riccati 递推求无约束最优首步控制增益 K_0。
    double S[n][n];
    double K0[m][n] = {};
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < n; ++j)
        {
            S[i][j] = (double) q_f[i * n + j];
        }
    }
    for (int step = N - 1; step >= 0; --step)
    {
        double SA[n][n] = {};
        double SB[n][m] = {};
        for (int i = 0; i < n; ++i)
        {
            for (int k = 0; k < n; ++k)
            {
                for (int j = 0; j < n; ++j)
                {
                    SA[i][j] += S[i][k] * (double) a_f[k * n + j];
                }
                for (int j = 0; j < m; ++j)
                {
                    SB[i][j] += S[i][k] * (double) b_f[k * m + j];
                }
            }
        }
        double H[m][m] = {};
        double G[m][n] = {};
        for (int i = 0; i < m; ++i)
        {
            for (int j = 0; j < m; ++j)
            {
                H[i][j] = (double) r_f[i * m + j];
                for (int k = 0; k < n; ++k)
                {
                    H[i][j] += (double) b_f[k * m + i] * SB[k][j];
                }
            }
            for (int j = 0; j < n; ++j)
            {
                for (int k = 0; k < n; ++k)
                {
                    G[i][j] += (double) b_f[k * m + i] * SA[k][j];
                }
            }
        }
        // 独立高斯-约当求 H * K = G。
        double aug[m][m + n];
        for (int i = 0; i < m; ++i)
        {
            for (int j = 0; j < m; ++j)
            {
                aug[i][j] = H[i][j];
            }
            for (int j = 0; j < n; ++j)
            {
                aug[i][m + j] = G[i][j];
            }
        }
        for (int col = 0; col < m; ++col)
        {
            const double piv = aug[col][col];
            for (int j = col; j < m + n; ++j)
            {
                aug[col][j] /= piv;
            }
            for (int row = 0; row < m; ++row)
            {
                if (row != col)
                {
                    const double f = aug[row][col];
                    for (int j = col; j < m + n; ++j)
                    {
                        aug[row][j] -= f * aug[col][j];
                    }
                }
            }
        }
        double K[m][n];
        for (int i = 0; i < m; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                K[i][j] = aug[i][m + j];
            }
        }
        if (step == 0)
        {
            for (int i = 0; i < m; ++i)
            {
                for (int j = 0; j < n; ++j)
                {
                    K0[i][j] = K[i][j];
                }
            }
        }
        double S_next[n][n] = {};
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                double val = (double) q_f[i * n + j];
                for (int k = 0; k < n; ++k)
                {
                    val += (double) a_f[k * n + i] * SA[k][j];
                }
                for (int k = 0; k < m; ++k)
                {
                    val -= G[k][i] * K[k][j];
                }
                S_next[i][j] = val;
            }
        }
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j < n; ++j)
            {
                S[i][j] = S_next[i][j];
            }
        }
    }

    const float x0[4] = {1.2f, -0.8f, 0.6f, -1.1f};
    mpc.Set_Now(Make_Vec<n>(x0));
    s.check(mpc.TIM_Calculate_PeriodElapsedCallback() && mpc.Is_Converged(), "4-input MPC converged");
    const Class_Matrix_f32<m, 1> u_mpc = mpc.Get_Out();
    double max_err = 0.0;
    for (int i = 0; i < m; ++i)
    {
        double expected = 0.0;
        for (int j = 0; j < n; ++j)
        {
            expected -= K0[i][j] * (double) x0[j];
        }
        max_err = fmax(max_err, fabs((double) u_mpc.Data[i] - expected));
    }
    s.metric("four_input_riccati_oracle_error", max_err, "control");
    s.check(max_err < 1.0e-5, "4-input Cholesky Riccati matches double finite-horizon oracle");
}

// 4. 全向底盘 2D 加速度圆闭环跟踪 + 10000 样本长尾耗时与迭代分布统计。
static void Case_Closed_Loop_Ball_And_Tail_Stats()
{
    bench::Suite &s = *Current_Suite;

    // 4 状态 (px, py, vx, vy)，2 输入 (ax, ay)，dt = 0.05s，N = 12
    constexpr float dt = 0.05f;
    const float a_f[16] = {
        1.0f, 0.0f, dt,   0.0f,
        0.0f, 1.0f, 0.0f, dt,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f
    };
    const float b_f[8] = {
        0.5f * dt * dt, 0.0f,
        0.0f,           0.5f * dt * dt,
        dt,             0.0f,
        0.0f,           dt
    };
    const float q_f[16] = {
        8.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 8.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.5f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.5f
    };
    const float r_f[4] = {0.2f, 0.0f, 0.0f, 0.2f};
    const float u_lo[2] = {-3.0f, -3.0f};
    const float u_hi[2] = {3.0f, 3.0f};

    static Class_MPC<4, 2, 12> mpc;
    static Class_MPC<4, 2, 12>::Struct_Init_Workspace ws;
    s.check(mpc.Init(Make_Mat<4, 4>(a_f), Make_Mat<4, 2>(b_f),
                     Make_Mat<4, 4>(q_f), Make_Mat<2, 2>(r_f), Make_Mat<4, 4>(q_f),
                     Make_Vec<2>(u_lo), Make_Vec<2>(u_hi), ws, 1.0f, 24, 1.0e-3f, true),
            "init planar ball MPC");
    s.check(mpc.Set_Input_Ball(Class_MPC<4, 2, 12>::ALL_CONTROLS, 2.0f), "set acceleration circle r=2");

    const float target[4] = {1.5f, 1.5f, 0.0f, 0.0f};
    mpc.Set_Ref(Make_Vec<4>(target));
    float x[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool hit_circle = false;
    double max_norm = 0.0;
    for (int k = 0; k < 120; ++k)
    {
        mpc.Set_Now(Make_Vec<4>(x));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "planar ball step feasible");
        const Class_Matrix_f32<2, 1> u = mpc.Get_Out();
        const double norm = hypot((double) u.Data[0], (double) u.Data[1]);
        max_norm = fmax(max_norm, norm);
        s.check(norm <= 2.0 + 1.0e-6, "acceleration stays inside circle");
        if (norm > 1.98)
        {
            hit_circle = true;
        }
        x[0] += dt * x[2] + 0.5f * dt * dt * u.Data[0];
        x[1] += dt * x[3] + 0.5f * dt * dt * u.Data[1];
        x[2] += dt * u.Data[0];
        x[3] += dt * u.Data[1];
    }
    const double final_pos_err = hypot((double) x[0] - 1.5, (double) x[1] - 1.5);
    s.metric("planar_ball_closed_loop_max_norm", max_norm, "m/s^2");
    s.metric("planar_ball_closed_loop_final_err", final_pos_err, "m");
    s.check(hit_circle && final_pos_err < 0.02, "isotropic circle active and converges to target");

    // 10000 样本随机初态长尾统计
    constexpr int samples = 10000;
    std::vector<double> times_us;
    std::vector<uint32_t> iters;
    times_us.reserve(samples);
    iters.reserve(samples);
    uint32_t rng = 0x20261213U;
    int certified = 0;
    for (int i = 0; i < samples; ++i)
    {
        const float sample_x[4] = {
            Uniform_Range(rng, -2.0f, 2.0f),
            Uniform_Range(rng, -2.0f, 2.0f),
            Uniform_Range(rng, -1.5f, 1.5f),
            Uniform_Range(rng, -1.5f, 1.5f)
        };
        mpc.Set_Now(Make_Vec<4>(sample_x));
        const bench::Clock::time_point t0 = bench::Clock::now();
        const bool ok = mpc.TIM_Calculate_PeriodElapsedCallback();
        const double dt_us = std::chrono::duration<double, std::micro>(bench::Clock::now() - t0).count();
        if (ok)
        {
            ++certified;
        }
        times_us.push_back(dt_us);
        iters.push_back(mpc.Get_Iterations());
    }
    std::sort(times_us.begin(), times_us.end());
    std::sort(iters.begin(), iters.end());
    s.metric("conic_10k_p50_us", times_us[samples / 2], "us");
    s.metric("conic_10k_p99_us", times_us[(samples * 99) / 100], "us");
    s.metric("conic_10k_max_us", times_us[samples - 1], "us");
    s.metric("conic_10k_max_iters", (double) iters[samples - 1], "iter");
    s.check(certified == samples, "all 10k random planar ball states certified");

    // M3. 多步（N=4）SOC 摩擦锥独立投影梯度 Oracle 对照（验证整条多步输入序列最优性，而非仅单步或纯闭环）
    {
        constexpr int N4 = 4;
        const float a3[9] = {0.9f, 0.05f, 0.0f, 0.0f, 0.9f, 0.05f, 0.0f, 0.0f, 0.85f};
        const float b3[9] = {0.2f, 0.0f, 0.0f, 0.0f, 0.2f, 0.0f, 0.0f, 0.0f, 0.25f};
        const float q3[9] = {4.0f, 0.0f, 0.0f, 0.0f, 4.0f, 0.0f, 0.0f, 0.0f, 3.0f};
        const float r3[9] = {0.5f, 0.0f, 0.0f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.4f};
        const float lo3[3] = {-4.0f, -4.0f, 0.0f};
        const float hi3[3] = {4.0f, 4.0f, 4.0f};
        const float x0_3[3] = {1.2f, -0.9f, -0.8f};
        const double mu = 0.6;

        Class_MPC<3, 3, N4> mpc_soc;
        Class_MPC<3, 3, N4>::Struct_Init_Workspace ws_soc;
        s.check(mpc_soc.Init(Make_Mat<3, 3>(a3), Make_Mat<3, 3>(b3),
                             Make_Mat<3, 3>(q3), Make_Mat<3, 3>(r3), Make_Mat<3, 3>(q3),
                             Make_Vec<3>(lo3), Make_Vec<3>(hi3), ws_soc, 1.2f, 32, 1.0e-5f, false) &&
                mpc_soc.Set_Input_Friction_Cone(0x3, 2, (float) mu),
                "M3 init N=4 SOC oracle MPC");
        mpc_soc.Set_Now(Make_Vec<3>(x0_3));
        s.check(mpc_soc.TIM_Calculate_PeriodElapsedCallback(), "M3 solve N=4 friction-cone MPC");

        // 独立 double 投影梯度求解器（直接最小化多步二次代价，每步投影到摩擦锥 ∩ 盒）
        double u_pg[N4][3] = {};
        for (int it = 0; it < 4000; ++it)
        {
            double x_tr[N4 + 1][3] = {};
            for (int i = 0; i < 3; ++i) x_tr[0][i] = (double) x0_3[i];
            for (int k = 0; k < N4; ++k)
            {
                for (int i = 0; i < 3; ++i)
                {
                    double sum = 0.0;
                    for (int j = 0; j < 3; ++j) sum += (double) a3[i * 3 + j] * x_tr[k][j] + (double) b3[i * 3 + j] * u_pg[k][j];
                    x_tr[k + 1][i] = sum;
                }
            }
            double p_ad[3] = {};
            for (int i = 0; i < 3; ++i) p_ad[i] = (double) q3[i * 3 + i] * x_tr[N4][i];
            double grad[N4][3] = {};
            for (int k = N4 - 1; k >= 0; --k)
            {
                for (int i = 0; i < 3; ++i)
                {
                    double g = (double) r3[i * 3 + i] * u_pg[k][i];
                    for (int s_i = 0; s_i < 3; ++s_i) g += (double) b3[s_i * 3 + i] * p_ad[s_i];
                    grad[k][i] = g;
                }
                if (k > 0)
                {
                    double p_prev[3] = {};
                    for (int i = 0; i < 3; ++i)
                    {
                        double sum = (double) q3[i * 3 + i] * x_tr[k][i];
                        for (int j = 0; j < 3; ++j) sum += (double) a3[j * 3 + i] * p_ad[j];
                        p_prev[i] = sum;
                    }
                    for (int i = 0; i < 3; ++i) p_ad[i] = p_prev[i];
                }
            }
            const double step_sz = 0.2;
            for (int k = 0; k < N4; ++k)
            {
                double v[3];
                for (int i = 0; i < 3; ++i) v[i] = u_pg[k][i] - step_sz * grad[k][i];
                // 交替投影到 Box ∩ FrictionCone
                for (int ap = 0; ap < 12; ++ap)
                {
                    for (int i = 0; i < 3; ++i)
                    {
                        if (v[i] < (double) lo3[i]) v[i] = (double) lo3[i];
                        if (v[i] > (double) hi3[i]) v[i] = (double) hi3[i];
                    }
                    const double s_n = hypot(v[0], v[1]);
                    const double t_n = v[2];
                    if (t_n >= 0.0 && s_n <= mu * t_n) break;
                    if (mu * s_n + t_n <= 0.0) { v[0] = v[1] = v[2] = 0.0; }
                    else
                    {
                        const double ts = (mu * s_n + t_n) / (1.0 + mu * mu);
                        const double sc = s_n > 0.0 ? (mu * ts) / s_n : 0.0;
                        v[0] *= sc; v[1] *= sc; v[2] = ts;
                    }
                }
                for (int i = 0; i < 3; ++i) u_pg[k][i] = v[i];
            }
        }

        double max_seq_err = 0.0;
        for (int k = 0; k < N4; ++k)
        {
            Class_Matrix_f32<3, 1> u_k;
            s.check(mpc_soc.Get_Predicted_Input(k, u_k), "M3 read N=4 SOC predicted input");
            for (int i = 0; i < 3; ++i)
            {
                max_seq_err = fmax(max_seq_err, fabs((double) u_k.Data[i] - u_pg[k][i]));
            }
        }
        s.metric("multistep_soc_oracle_max_err", max_seq_err, "u");
        s.check(max_seq_err < 1.0e-3, "N=4 friction-cone MPC matches independent multi-step SOC oracle");
    }
}

struct Timing_Conic_Step
{
    Class_MPC<4, 2, 12> *Mpc;
    float operator()(int i) const
    {
        const float x[4] = {
            0.01f * (float) (i % 100) - 0.5f,
            0.01f * (float) ((i * 7) % 100) - 0.5f,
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
    bench::Suite suite("test_mpc_conic");
    Current_Suite = &suite;

    suite.run("MPC", "conic_single_step_analytic_oracles", Case_Single_Step_Analytic_Cones);
    suite.run("MPC", "conic_empty_intersection_and_one_iter_cert", Case_Empty_Intersection_And_One_Iter_Certification);
    suite.run("MPC", "conic_four_input_riccati_oracle", Case_Four_Input_NonDiagonal_Riccati_Oracle);
    suite.run("MPC", "conic_closed_loop_ball_and_10k_tail", Case_Closed_Loop_Ball_And_Tail_Stats);

    static Class_MPC<4, 2, 12> timing_mpc;
    static Class_MPC<4, 2, 12>::Struct_Init_Workspace timing_ws;
    constexpr float dt = 0.05f;
    const float a_f[16] = {1.0f, 0.0f, dt, 0.0f, 0.0f, 1.0f, 0.0f, dt, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const float b_f[8] = {0.5f * dt * dt, 0.0f, 0.0f, 0.5f * dt * dt, dt, 0.0f, 0.0f, dt};
    const float q_f[16] = {8.0f, 0.0f, 0.0f, 0.0f, 0.0f, 8.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1.5f};
    const float r_f[4] = {0.2f, 0.0f, 0.0f, 0.2f};
    const float u_lo[2] = {-3.0f, -3.0f};
    const float u_hi[2] = {3.0f, 3.0f};
    timing_mpc.Init(Make_Mat<4, 4>(a_f), Make_Mat<4, 2>(b_f),
                    Make_Mat<4, 4>(q_f), Make_Mat<2, 2>(r_f), Make_Mat<4, 4>(q_f),
                    Make_Vec<2>(u_lo), Make_Vec<2>(u_hi), timing_ws, 1.0f, 24, 1.0e-3f, true);
    timing_mpc.Set_Input_Ball(Class_MPC<4, 2, 12>::ALL_CONTROLS, 2.0f);
    Timing_Conic_Step bench_step;
    bench_step.Mpc = &timing_mpc;
    suite.timing("MPC", "conic_4state_2input_12step_ball", 10000, bench_step);

    return suite.finish(argc, argv);
}
