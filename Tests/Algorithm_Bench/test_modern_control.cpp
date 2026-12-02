#include "bench_common.h"
#include "alg_cbf.h"
#include "alg_fuzzy.h"
#include "alg_lqr.h"
#include "alg_mpc.h"
#include "alg_smc.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace {
using Scalar = Class_Matrix_f32<1, 1>;
using Pair = Class_Matrix_f32<2, 1>;

Scalar scalar(float x)
{
    return Scalar(&x);
}

Pair pair(float x, float y)
{
    const float data[] = {x, y};
    return Pair(data);
}

void test_lqr(bench::Suite &s)
{
    Class_LQR<2, 1> lqr;
    const float gain[] = {2.0f, 1.8f};
    const Class_Matrix_f32<1, 2> k(gain);
    s.run("LQR", "saturated_double_integrator", [&] {
        s.check(lqr.Init(k, scalar(-1.5f), scalar(1.5f)), "initialize feedback");
        // Zero-order-hold double integrator, compared with a separate binary64 loop.
        constexpr double dt = 0.05;
        double x = 1.3, v = -0.4, ref_x = x, ref_v = v;
        double max_error = 0.0;
        int saturated = 0;
        for (int i = 0; i < 350; ++i) {
            lqr.Set_Now(pair((float)x, (float)v));
            s.check(lqr.TIM_Calculate_PeriodElapsedCallback(), "finite feedback");
            const double u = lqr.Get_Out().Data[0];
            const double reference = std::clamp(-2.0 * ref_x - 1.8 * ref_v, -1.5, 1.5);
            s.check(std::abs(u) <= 1.5, "hard input limit");
            saturated += std::abs(u) == 1.5;
            max_error = std::max(max_error, std::abs(u - reference));
            x += dt * v + 0.5 * dt * dt * u;
            v += dt * u;
            ref_x += dt * ref_v + 0.5 * dt * dt * reference;
            ref_v += dt * reference;
        }
        s.metric("max_feedback_error", max_error, "control");
        s.metric("final_state_norm", std::hypot(x, v), "normalized");
        s.check(saturated > 0 && saturated < 350 && max_error < 1e-6, "clipped and linear phases match oracle");
        s.check(std::hypot(x, v) < 1e-5, "closed loop reaches rest");
    });
    s.run("LQR", "invalid_gain_state_and_fallback", [&] {
        s.check(lqr.Init(k, scalar(0.25f), scalar(1.5f)), "positive actuator range");
        const float bad_gain[] = {INFINITY, 0};
        s.check(!lqr.Set_Gain(Class_Matrix_f32<1, 2>(bad_gain)), "infinite gain rejected");
        s.check(!lqr.Init(k, scalar(1), scalar(-1)), "reversed bounds rejected");
        for (float bad : {NAN, INFINITY}) {
            lqr.Set_Now(pair(bad, 0));
            s.check(!lqr.TIM_Calculate_PeriodElapsedCallback() && lqr.Get_Out().Data[0] == 0.25f,
                    "all invalid feedback falls back to nearest admissible zero");
        }
        lqr.Set_Now(pair(-0.4f, 0));
        s.check(lqr.TIM_Calculate_PeriodElapsedCallback() && lqr.Get_Out().Data[0] == 0.8f,
                "last valid configuration retained");
    });
    s.timing("LQR", "two_state_feedback", 200000, [&](int i) {
        lqr.Set_Now(pair(-0.001f * (float)(i % 700), 0.1f));
        lqr.TIM_Calculate_PeriodElapsedCallback();
        return lqr.Get_Out().Data[0];
    });
}

void test_mpc(bench::Suite &s)
{
    constexpr int horizon = 6;
    Class_MPC<1, 1, horizon> mpc;
    const Scalar one = scalar(1);
    const double p = (1.0 + std::sqrt(5.0)) / 2.0;
    const double k = p / (1.0 + p); // exact DARE solution for A=B=Q=R=1
    s.run("MPC", "wide_bounds_match_analytic_lqr", [&] {
        s.check(mpc.Init(one, one, one, one, scalar((float)p), scalar(-20), scalar(20),
                         0.5f, 32, 1e-6f), "initialize MPC with DARE terminal weight");
        double max_error = 0.0;
        for (int i = -12; i <= 12; ++i) {
            const float x = i * 0.25f;
            mpc.Set_Now(scalar(x));
            s.check(mpc.TIM_Calculate_PeriodElapsedCallback() && mpc.Is_Converged(), "ADMM converged");
            const double error = std::abs(mpc.Get_Out().Data[0] + k * x);
            s.check(std::isfinite(error) && error < 3e-6, "first move matches analytic optimum");
            max_error = std::max(max_error, error);
        }
        s.metric("max_unconstrained_first_move_error", max_error, "control");
    });
    s.run("MPC", "state_input_boxes_and_closed_loop", [&] {
        s.check(mpc.Set_Input_Bounds(scalar(-0.125f), scalar(0.125f)) &&
                mpc.Set_State_Bounds(scalar(-0.5f), scalar(0.5f)), "enable state and input boxes");
        // Reference is outside the state box. Check every advertised prediction,
        // recovering each planned input from x[k+1] - x[k] for this plant.
        mpc.Set_Ref(one);
        float x = -0.375f;
        bool touched_limit = false;
        double max_violation = 0;
        for (int t = 0; t < 24; ++t) {
            mpc.Set_Now(scalar(x));
            s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "feasible predicted sequence");
            const float first_move = mpc.Get_Out().Data[0];
            s.check(std::isfinite(first_move) && std::abs(first_move) <= 0.125f, "published input is admissible");
            touched_limit |= std::abs(first_move) > 0.124f;
            float previous = x;
            for (int t_pred = 1; t_pred <= horizon; ++t_pred) {
                Scalar pred;
                s.check(mpc.Get_Predicted_State(t_pred, pred), "prediction can be read");
                const float next = pred.Data[0];
                s.check(std::isfinite(next) && next >= -0.5f && next <= 0.5f, "certified state box");
                const double u = (double)next - previous;
                max_violation = std::max(max_violation, std::abs(u) - 0.125);
                if (t_pred == 1)
                    s.check(std::abs(u - first_move) < 8e-8, "first prediction matches applied input");
                previous = next;
            }
            x += first_move;
        }
        s.metric("max_reconstructed_input_box_violation", max_violation, "control");
        s.check(max_violation < 8e-8 && touched_limit && x > 0.499f, "inputs respected and tracking reaches state limit");
    });
    s.run("MPC", "infeasible_invalid_and_singular", [&] {
        s.check(!mpc.Init(one, one, one, scalar(0), one, scalar(-1), one), "singular input weight rejected");
        s.check(!mpc.Set_Input_Bounds(scalar(NAN), one), "invalid input bound rejected");
        s.check(!mpc.Set_State_Bounds(scalar(-1), one, 2U), "invalid state mask rejected");
        for (float x : {4.0f, NAN, INFINITY}) {
            mpc.Set_Now(scalar(x));
            Scalar pred;
            s.check(!mpc.TIM_Calculate_PeriodElapsedCallback() && !mpc.Is_Converged() &&
                    !mpc.Get_Predicted_State(1, pred) && mpc.Get_Out().Data[0] == 0,
                    "infeasible or invalid input clears prediction and uses safe fallback");
        }
        mpc.Set_Now(scalar(0));
        s.check(mpc.TIM_Calculate_PeriodElapsedCallback(), "solver recovers on next finite feasible state");
    });
    s.timing("MPC", "six_stage_state_input_constrained_solve", 12000, [&](int i) {
        mpc.Set_Now(scalar(0.001f * (float)(i % 128)));
        mpc.TIM_Calculate_PeriodElapsedCallback();
        return mpc.Get_Out().Data[0];
    });
}

void test_cbf(bench::Suite &s)
{
    Class_CBF_Scalar cbf;
    s.run("CBF", "first_order_projection_and_invariance", [&] {
        double max_violation = 0, max_projection_error = 0;
        for (float b : {-1.25f, 1.25f}) {
            constexpr float alpha = 1.7f, drift = 0.125f;
            s.check(cbf.Init_First_Order(-1, 1, alpha, b, -2, 2), "initialize signed input gain");
            for (int ix = -20; ix <= 20; ++ix) {
                const float x = ix / 20.f;
                for (float nom : {-2.f, -0.15f, 0.f, 0.15f, 2.f}) {
                    s.check(cbf.Filter_First_Order(nom, x, drift), "barrier feasible");
                    const double u = cbf.Get_Out(), xdot = drift + b * u;
                    const double hdot_lower = xdot + alpha * (1.0 + x);
                    const double hdot_upper = -xdot + alpha * (1.0 - x);
                    max_violation = std::max({max_violation, -hdot_lower, -hdot_upper});
                    // Clip the requested STATE DERIVATIVE first, then map it back to the input.
                    const double safe_rate = std::clamp(drift + (double)b * nom,
                                                        -alpha * (1.0 + x), alpha * (1.0 - x));
                    const double oracle = (safe_rate - drift) / b;
                    s.check(std::isfinite(u) && std::abs(u) <= 2, "finite actuator output");
                    max_projection_error = std::max(max_projection_error, std::abs(u - oracle));
                    if (ix == 0 && nom == 0.15f)
                        s.check(!cbf.Is_Active() && u == nom, "interior nominal command unchanged");
                }
            }
            double x = 0;
            for (int i = 0; i < 400; ++i) {
                const float nominal = i < 200 ? 2.f : -2.f;
                s.check(cbf.Filter_First_Order(nominal, (float)x, drift), "forward simulation feasible");
                x += 0.03125 * (drift + b * (double)cbf.Get_Out());
                s.check(std::abs(x) <= 1.0 + 5e-8, "forward-invariant safe set");
            }
        }
        s.metric("max_barrier_inequality_violation", max_violation, "state/s");
        s.metric("max_scalar_projection_error", max_projection_error, "control");
        s.check(max_projection_error < 3e-7 && max_violation < 3e-7, "projection and both barriers meet float accuracy");
    });
    s.run("CBF", "second_order_and_infeasible_fallback", [&] {
        s.check(cbf.Init_Second_Order(-1, 1, 1.5f, 2.5f, 1, -2, 2), "second-order init");
        s.check(cbf.Filter_Second_Order(1, 1, 0.25f) && cbf.Get_Out() == -1 && cbf.Is_Active(),
                "upper second-order barrier counteracts outward velocity");
        s.check(cbf.Filter_Second_Order(-1, -1, -0.25f) && cbf.Get_Out() == 1, "lower second-order barrier");
        s.check(!cbf.Filter_Second_Order(1, 1, 1) && cbf.Get_Out() == -2 && cbf.Is_Active(),
                "infeasible request uses maximum available braking");
        s.check(!cbf.Filter_Second_Order(NAN, 0, 0) && cbf.Get_Out() == 0, "invalid nominal fallback");
        s.check(!cbf.Filter_Second_Order(0, 0, INFINITY) && cbf.Get_Out() == 0, "invalid rate fallback");
        s.check(!cbf.Init_First_Order(-1, 1, 1, 0, -1, 1), "zero control authority rejected");
    });
    s.run("CBF", "soft_qp_oblique_constraint", [&] {
        Class_CBF_QP<2, 1> qp;
        const float weight = 20;
        s.check(qp.Init(pair(-2, -2), pair(2, 2), weight, 32, 1e-6f) &&
                qp.Add_Constraint(pair(1, 2), 0.3f), "single oblique soft constraint");
        s.check(qp.Solve(pair(-0.5f, 0.1f)) && qp.Is_Converged(), "soft QP converged");
        // For this interior optimum, u = nominal + lambda*a and slack = lambda/w.
        const double lambda = 0.6 / (5.0 + 1.0 / weight);
        const double error = std::max(std::abs(qp.Get_Out().Data[0] - (-0.5 + lambda)),
                                      std::abs(qp.Get_Out().Data[1] - (0.1 + 2.0 * lambda)));
        s.metric("max_soft_qp_optimum_error", error, "control");
        s.check(error < 1e-6, "soft optimum matches KKT solution");
    });
    s.timing("CBF", "second_order_scalar_projection", 200000, [&](int i) {
        cbf.Filter_Second_Order(1, 0.001f * (float)(i % 1000), 0.25f);
        return cbf.Get_Out();
    });
}

void test_smc(bench::Suite &s)
{
    Class_SMC smc;
    s.run("SMC", "reaching_law_and_boundary_layer", [&] {
        s.check(smc.Init(2, 1.5f, 2, 0.2f, 1), "second-order plant");
        double x = 1, v = 0, max_error = 0;
        constexpr double dt = 1.0 / 1024.0;
        for (int i = 0; i < 6000; ++i) {
            smc.Set_Now((float)x, (float)v);
            smc.TIM_Calculate_PeriodElapsedCallback();
            const double u = smc.Get_Out(), surface = -v - 2*x;
            const double surface_dot = -u - 2*v;
            const double ideal = -1.5*surface - 2.0*std::clamp(surface / 0.2, -1.0, 1.0);
            max_error = std::max(max_error, std::abs(surface_dot - ideal));
            s.check(std::isfinite(u) && (std::abs(surface) <= 0.2 || surface * surface_dot < 0),
                    "surface approaches layer from outside");
            x += dt * v;
            v += dt * u;
        }
        s.metric("max_reaching_law_error", max_error, "state/s^2");
        s.check(max_error < 2e-6 && std::hypot(x, v) < 1e-4, "independent plant contracts to rest");
        for (float surface : {-0.01f, -0.001f, 0.f, 0.001f, 0.01f}) {
            smc.Set_Now(-0.5f*surface, 0);
            smc.TIM_Calculate_PeriodElapsedCallback();
            s.check(std::abs(smc.Get_Out() - 11.5*surface) < 1e-7, "continuous small-signal command in layer");
        }
    });
    s.run("SMC", "malformed_configuration", [&] {
        s.check(!smc.Init(2, NAN, 2, 0.2f, 1) && !smc.Init(2, 1, INFINITY, 0.2f, 1) &&
                !smc.Init(2, 1, 2, 0, 1) && !smc.Init(2, 1, 2, 0.2f, 0), "nonfinite and singular gains rejected");
    });
    s.run("SMC", "finite_surface_overflow_with_zero_reaching_gain", [&] {
        Class_SMC extreme;
        s.check(extreme.Init(2, 0, 1, 1, 1, 1), "allowed constant-rate mode with hard limit");
        extreme.Set_Target(std::numeric_limits<float>::max());
        extreme.TIM_Calculate_PeriodElapsedCallback();
        const float out = extreme.Get_Out();
        s.expect(std::isfinite(out) && out == 1, "SMC_ZERO_TIMES_OVERFLOW",
                 "User_File/Middleware/Algorithm/SMC/alg_smc.cpp:84",
                 "Init(2,0,1,1,1,1); Set_Target(FLT_MAX); all other inputs zero; calculate once",
                 "u=1 from the bounded switching term and K=0",
                 "u=" + std::to_string(out) + ", surface=" + std::to_string(extreme.Get_Surface()));
    });
    s.timing("SMC", "second_order_feedback", 200000, [&](int i) {
        smc.Set_Now(0.001f * (float)(i % 700), 0.1f);
        smc.TIM_Calculate_PeriodElapsedCallback();
        return smc.Get_Out();
    });
}

void test_fuzzy(bench::Suite &s)
{
    const float xs[] = {-1.f, 0.2f, 2.f}, ys[] = {-2.f, 1.f};
    float rules[12];
    int row = 0;
    for (float x : xs) {
        for (float y : ys) {
            rules[row++] = 1.4f*x + 0.7f*y;
            rules[row++] = x*y;
        }
    }
    Struct_Fuzzy_Sugeno_Config config{xs, ys, rules, 3, 2, 2, 12};
    Class_Fuzzy_Sugeno fuzzy;
    s.run("Fuzzy", "saturated_monotone_bilinear_table", [&] {
        s.check(fuzzy.Init(config), "valid two-output rule table");
        double max_error = 0;
        for (int j = -30; j <= 20; ++j) {
            const float y = j * 0.1f;
            double previous = -INFINITY;
            for (int i = -20; i <= 30; ++i) {
                const float x = i * 0.1f;
                float out[2] = {};
                s.check(fuzzy.Calculate(x, y, out), "finite input accepted");
                const double a = std::clamp(x, -1.f, 2.f), b = std::clamp(y, -2.f, 1.f);
                s.check(std::isfinite(out[0]) && std::isfinite(out[1]) && out[0] >= previous,
                        "monotonic in first input, including plateaus at both ends");
                previous = out[0];
                max_error = std::max({max_error, std::abs(out[0] - (1.4*a + 0.7*b)), std::abs(out[1] - a*b)});
            }
        }
        s.metric("max_bilinear_interpolation_error", max_error, "output");
        s.check(max_error < 1e-6, "both channels reproduce the clamped analytic surfaces");
    });
    s.run("Fuzzy", "invalid_inputs_and_table", [&] {
        float out[] = {10, 20};
        s.check(!fuzzy.Calculate(NAN, 0, out) && !fuzzy.Calculate(0, INFINITY, out) &&
                !fuzzy.Calculate(0, 0, nullptr) && out[0] == 10 && out[1] == 20, "invalid inputs preserve buffer");
        const float duplicate[] = {0, 0, 1};
        auto invalid = config;
        invalid.Input_1_Nodes = duplicate;
        s.check(!fuzzy.Init(invalid) && fuzzy.Calculate(2, 1, out) && out[1] == 2, "rejected zero-width interval retains valid table");
    });
    s.timing("Fuzzy", "bilinear_two_output_inference", 200000, [&](int i) {
        float out[2] = {};
        fuzzy.Calculate(0.001f * (float)(i % 2000), 0.3f, out);
        return out[0] + out[1];
    });
}
}

int main(int argc, char **argv)
{
    bench::Suite s("test_modern_control");
    test_lqr(s);
    test_mpc(s);
    test_cbf(s);
    test_smc(s);
    test_fuzzy(s);
    return s.finish(argc, argv);
}
