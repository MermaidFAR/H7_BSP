#include "bench_common.h"
#include "alg_filter_alpha_beta.h"
#include "alg_filter_frequency.h"
#include "alg_filter_iir.h"
#include "alg_filter_one_euro.h"
#include "alg_filter_polynomial.h"
#include "alg_slope.h"
#include "alg_trajectory.h"

#include <algorithm>
#include <array>

namespace {
constexpr double pi = 3.14159265358979323846;
constexpr int repetitions = 50000;

// Each measured filter step includes the setter, update and scalar observation.
template <class Filter>
float apply(Filter &filter, float x)
{
    filter.Set_Now(x);
    filter.TIM_Calculate_PeriodElapsedCallback();
    return filter.Get_Out();
}

void alpha_beta(bench::Suite &s)
{
    s.run("AlphaBeta", "step_and_variable_period_ramp", [&] {
        Class_Filter_Alpha_Beta f;
        s.check(f.Init(0.05f, 0.004f), "time constant configuration");
        f.Reset(0);
        double tail = 0.0;
        for (int i = 1; i <= 500; ++i) {
            const double out = apply(f, 3.0f);
            s.check(std::isfinite(out), "finite step response");
            if (i > 250) tail = std::max(tail, std::abs(out - 3));
        }
        s.metric("step_tail_max_error", tail, "position");
        s.check(tail < 1e-5, "constant input settles");
        f.Reset();
        double t = 0.0, position_error = 0.0, velocity_error = 0.0, prediction_error = 0.0;
        for (int i = 0; i < 600; ++i) {
            const float dt = i % 2 ? 0.003f : 0.005f;
            t += dt;
            s.check(f.Update(2.0 - 1.25*t, dt), "accept asynchronous sample");
            s.check(std::isfinite(f.Get_Position()) && std::isfinite(f.Get_Velocity()) &&
                    std::isfinite(f.Predict_Position(0.1f)), "finite ramp estimate and prediction");
            if (i < 250) continue;
            position_error = std::max(position_error, std::abs(f.Get_Position() - (2.0 - 1.25*t)));
            velocity_error = std::max(velocity_error, std::abs(f.Get_Velocity() + 1.25));
            prediction_error = std::max(prediction_error, std::abs(f.Predict_Position(0.1f) - (2.0 - 1.25*(t+0.1))));
        }
        s.metric("ramp_tail_max_position_error", position_error, "position");
        s.metric("ramp_tail_max_velocity_error", velocity_error, "position/s");
        s.metric("prediction_max_error", prediction_error, "position");
        s.check(position_error < 2e-5 && velocity_error < 2e-4 && prediction_error < 5e-5, "track analytic ramp");
    });
    s.run("AlphaBeta", "rejected_updates_preserve_state", [&] {
        Class_Filter_Alpha_Beta f;
        s.check(!f.Update(1, 0.1f) && !f.Init(0, 1) && f.Init_Gain(0.4f, 0.1f, 0.1f), "initialization bounds");
        f.Reset(2, -0.5f);
        s.check(!f.Update(NAN, 1) && !f.Update(1, 0) && !f.Update(1, INFINITY), "reject invalid inputs");
        s.check(f.Get_Position() == 2 && f.Get_Velocity() == -0.5f, "last valid estimate retained");
    });
    Class_Filter_Alpha_Beta f;
    f.Init(0.05f, 0.004f);
    s.timing("AlphaBeta", "fixed_period_update", repetitions, [&](int i){ return apply(f, i % 32); });
}

void iir(bench::Suite &s)
{
    s.run("IIR", "ten_thousand_step_dc_gain", [&] {
        Class_Filter_IIR_First_Order first;
        Class_Filter_IIR_Second_Order_Notch notch;
        Class_Filter_IIR_Second_Order_Low_Pass low;
        first.Init(20, 1000);
        notch.Init(90, 1000, 3);
        low.Init(40, 1000, 0.70710678f);
        first.Reset(0);
        notch.Reset(0);
        low.Reset(0);
        double first_error = 0.0, dc = 0.0;
        for (int k = 1; k <= 10000; ++k) {
            const double y = apply(first, 1);
            const double n = apply(notch, 1);
            const double l = apply(low, 1);
            s.check(std::isfinite(y) && std::isfinite(n) && std::isfinite(l), "finite at every step");
            first_error = std::max(first_error, std::abs(y + std::expm1(-2*pi*20*k/1000)));
            if (k > 500) dc = std::max({dc, std::abs(y-1), std::abs(n-1), std::abs(l-1)});
        }
        s.metric("first_order_max_analytic_error", first_error, "amplitude");
        s.metric("three_filters_max_dc_gain_error", dc, "ratio");
        s.check(first_error < 1e-6 && dc < 3e-5, "unit DC gain and matched-pole step");
    });
    s.run("IIR", "first_order_invalid_configuration", [&] {
        Class_Filter_IIR_First_Order f;
        f.Init(NAN, 1000);
        f.Reset(0);
        const float out = apply(f, 1);
        s.expect(std::isfinite(out) && out == 1, "IIR-NAN-CUTOFF",
            "User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.cpp:36",
            "First_Order.Init(NaN,1000); Reset(0); Set_Now(1); tick",
            "Invalid cutoff selects finite unity bypass as documented in Init.", "unit step output=" + std::to_string(out));
    });
    s.run("IIR", "biquad_impulse_and_reset", [&] {
        Class_Filter_IIR_Second_Order_Notch notch;
        Class_Filter_IIR_Second_Order_Low_Pass low;
        // f = fs/4 and Q = 1/2 give a1 = a2 = 0, exposing each numerator directly.
        notch.Init(250, 1000, 0.5f);
        low.Init(250, 1000, 0.5f);
        notch.Reset(0);
        low.Reset(0);
        constexpr float n[] = {0.5f, 0, 0.5f, 0};
        constexpr float l[] = {0.25f, 0.5f, 0.25f, 0};
        for (unsigned i = 0; i < 4; ++i) {
            s.check(std::abs(apply(notch, i == 0 ? 1 : 0) - n[i]) < 1e-6f, "notch impulse");
            s.check(std::abs(apply(low, i == 0 ? 1 : 0) - l[i]) < 1e-6f, "low-pass impulse");
        }
        auto lifecycle = [&](auto &f) {
            f.Init(60, 1000, 2);
            f.Set_Now(NAN);
            f.TIM_Calculate_PeriodElapsedCallback();
            s.check(!f.Get_Initialized_Flag() && f.Get_Out() == 0, "wait for finite input");
            f.Set_Now(3);
            s.check(f.Get_Initialized_Flag() && f.Get_Out() == 3, "align first sample");
            s.check(std::abs(apply(f, INFINITY) - 3) < 1e-5f, "skip invalid input");
            f.Reset(-2);
            s.check(std::abs(apply(f, -2) + 2) < 1e-5f, "reset full history");
            f.Init(500, 1000, 1);
            s.check(!f.Get_Initialized_Flag() && f.Get_Out() == 0, "reinit clears history");
            s.check(apply(f, 2) == 2 && apply(f, -1) == -1, "Nyquist bypass");
            f.Init(60, 1000, NAN);
            f.Reset(1);
            s.check(apply(f, 0) == 0, "invalid Q bypass");
        };
        lifecycle(notch);
        lifecycle(low);
    });
    s.run("IIR", "low_cutoff_biquad_resolution", [&] {
        Class_Filter_IIR_Second_Order_Low_Pass f;
        f.Init(0.03125f, 1000, 0.70710678f);
        f.Reset(0);
        const double y = apply(f, 1);
        const double w = 2*pi*0.03125/1000;
        const double expected = std::pow(std::sin(w/2), 2) / (1 + std::sin(w)/(2*0.70710678));
        const double gain_error = std::abs(y/expected - 1);
        s.metric("low_cutoff_first_sample_relative_error", gain_error, "ratio");
        s.expect(gain_error < 1e-5, "IIR-ZERO-NUMERATOR",
            "User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.cpp:121",
            "Second_Order_Low_Pass.Init(0.03125,1000,0.70710678); Reset(0); unit step",
            "Positive b0 close to sin(w/2)^2/(1+sin(w)/(2Q)).",
            "First-sample output=" + bench::number(y) + ", expected=" + bench::number(expected));
    });
    Class_Filter_IIR_Second_Order_Low_Pass f;
    f.Init(40, 1000, 0.70710678f);
    s.timing("IIR", "second_order_low_pass", repetitions, [&](int i){ return apply(f, i % 32); });
}

void frequency(bench::Suite &s)
{
    s.run("Frequency", "four_multitone_responses", [&] {
        constexpr int fs = 1000;
        const std::array<int,3> tones = {20, 130, 350};
        const int pass[4][3] = {{1,0,0},{0,0,1},{0,1,0},{1,0,1}};
        double max_error = 0.0;
        for (int type = 0; type < 4; ++type) {
            Class_Filter_Frequency<100> f;
            s.check(f.Init(0, 0, (Enum_Filter_Frequency_Type)type, 75, 200, fs, Filter_Frequency_Window_BLACKMAN),
                    "configure FIR");
            std::array<double,3> re{}, im{};
            // A full second after 100 warm-up samples gives integer cycles for all tones.
            for (int i = 0; i < 100 + fs; ++i) {
                double input = 0.0;
                for (int hz : tones) input += std::sin(2*pi*hz*i/fs);
                const double y = apply(f, input);
                s.check(std::isfinite(y), "finite FIR output");
                if (i < 100) continue;
                for (int k = 0; k < 3; ++k) {
                    const double phase = 2*pi*tones[k]*i/fs;
                    re[k] += y*std::cos(phase);
                    im[k] += y*std::sin(phase);
                }
            }
            for (int k = 0; k < 3; ++k) {
                const double gain = 2*std::hypot(re[k], im[k])/fs;
                max_error = std::max(max_error, std::abs(gain - pass[type][k]));
            }
        }
        s.metric("multitone_max_gain_error", max_error, "ratio");
        s.check(max_error < 0.003, "passband and stopband amplitudes");
    });
    s.run("Frequency", "invalid_passband_and_order", [&] {
        Class_Filter_Frequency<11> f;
        s.check(!f.Init(0,0,Filter_Frequency_Type_HIGHPASS,0,20,100), "odd-order highpass rejected");
        s.check(!f.Init(0,0,Filter_Frequency_Type_BANDPASS,30,20,100), "inverted band rejected");
    });
    Class_Filter_Frequency<100> f;
    f.Init(0,0,Filter_Frequency_Type_LOWPASS,75,0,1000,Filter_Frequency_Window_BLACKMAN);
    s.timing("Frequency", "101_tap_low_pass", repetitions, [&](int i){ return apply(f, i % 32); });
}

void one_euro(bench::Suite &s)
{
    s.run("OneEuro", "noise_at_rest_and_fast_ramp", [&] {
        Class_Filter_One_Euro adaptive, fixed;
        s.check(adaptive.Init(1, 0.4f, 1, 0.005f) && fixed.Init(1, 0, 1, 0.005f), "initialize both filters");
        adaptive.Reset(0);
        double noise_energy = 0;
        for (int i = 0; i < 1200; ++i) {
            const double out = apply(adaptive, i%2 ? 0.05f : -0.05f);
            if (i >= 200) noise_energy += out*out;
        }
        const double noise_ratio = std::sqrt(noise_energy/1000)/0.05;
        adaptive.Reset(0);
        fixed.Reset(0);
        double fast = 0, baseline = 0;
        for (int i = 1; i <= 600; ++i) {
            const float x = i * 0.05f;  // 10 units/s
            const double ya = apply(adaptive, x), yf = apply(fixed, x);
            s.check(std::isfinite(ya) && std::isfinite(yf), "finite ramp samples");
            if (i > 200) {
                fast = std::max(fast, std::abs(x - ya));
                baseline = std::max(baseline, std::abs(x - yf));
            }
        }
        s.metric("rest_noise_rms_ratio", noise_ratio, "ratio");
        s.metric("fast_ramp_max_error", fast, "position");
        s.metric("fixed_cutoff_fast_ramp_max_error", baseline, "position");
        s.check(noise_ratio < 0.1 && fast < 0.3*baseline && fast > 0, "attenuate jitter and reduce fast tracking lag");
    });
    s.run("OneEuro", "invalid_readings_and_reconfiguration", [&] {
        Class_Filter_One_Euro f;
        s.check(f.Init(1) && apply(f, 2) == 2, "first sample");
        s.check(!f.Init(1,-1) && !f.Init(1,0,1,0), "reject bad config");
        s.check(apply(f, NAN) == 2 && apply(f, INFINITY) == 2, "retain steady sample");
    });
    Class_Filter_One_Euro f;
    f.Init(1,0.4f,1,0.005f);
    s.timing("OneEuro", "adaptive_update", repetitions, [&](int i){ return apply(f, i % 32); });
}

void polynomial(bench::Suite &s)
{
    s.run("Polynomial", "cubic_endpoint_and_derivatives", [&] {
        Class_Filter_Polynomial f;
        constexpr double dt = 0.125;
        s.check(f.Init(9,dt,3), "cubic configuration");
        double errors[4]{};
        for (int i = 0; i < 65; ++i) {
            const double t = i*dt - 4;
            const double x = 2 - t + 0.5*t*t - 0.125*t*t*t;
            const double y = apply(f, x);
            s.check(f.Get_Ready_Flag() == (i >= 8), "window readiness");
            if (i < 8) {
                s.check(y == x && f.Get_First_Derivative() == 0, "warm-up passthrough");
                continue;
            }
            const double residuals[] = {y-x, f.Get_First_Derivative()-(-1+t-0.375*t*t),
                f.Get_Second_Derivative()-(1-0.75*t), f.Get_Third_Derivative()+0.75};
            for (int k = 0; k < 4; ++k) {
                s.check(std::isfinite(residuals[k]), "finite fitted value and derivatives");
                errors[k] = std::max(errors[k], std::abs(residuals[k]));
            }
        }
        const char *units[] = {"U","U/s","U/s^2","U/s^3"};
        for (int k=0; k<4; ++k) {
            s.metric("max_error_derivative_"+std::to_string(k), errors[k], units[k]);
            s.check(errors[k] < 0.0003, "cubic order " + std::to_string(k));
        }
    });
    s.run("Polynomial", "invalid_window_and_reset", [&] {
        Class_Filter_Polynomial f;
        s.check(!f.Init(2,1,2) && !f.Init(34,1,2) && !f.Init(9,0,3) && f.Init(1,1,0), "window and order bounds");
        s.check(apply(f, 4) == 4 && f.Get_Third_Derivative() == 0, "one-sample constant fit");
        f.Reset(7);
        s.check(!f.Get_Ready_Flag() && f.Get_Out() == 7, "reset clears history");
    });
    Class_Filter_Polynomial f;
    f.Init(9,0.125f,3);
    s.timing("Polynomial", "nine_sample_cubic", repetitions, [&](int i){ return apply(f, i % 32); });
}

void trajectory(bench::Suite &s)
{
    s.run("Trajectory", "signed_rest_to_rest_bounded_motion", [&] {
        double max_v = 0, max_a = 0, max_j = 0, endpoint = 0;
        for (int sign : {-1, 1}) {
            Class_Trajectory t;
            constexpr float dt = 0.002f;
            s.check(t.Init(1.25f,2,10,dt) && t.Set_Target_Position(sign*3), "configure rest-to-rest move");
            double a = 0;
            bool finished = false;
            for (int i = 1; i <= 3000; ++i) {
                const auto status = t.TIM_Calculate_PeriodElapsedCallback();
                const double p = t.Get_Position(), v = t.Get_Velocity(), next_a = t.Get_Acceleration();
                s.check(status != TRAJECTORY_ERROR && std::isfinite(p+v+next_a), "valid planned state");
                max_v = std::max(max_v,std::abs(v));
                max_a = std::max(max_a,std::abs(next_a));
                max_j = std::max(max_j,std::abs(next_a-a)/dt);
                a = next_a;
                if (i == 1) s.check(std::abs(p - sign*10.0*dt*dt*dt/6) < 1e-11, "initial jerk integration");
                if (status == TRAJECTORY_FINISHED) {
                    endpoint = std::max(endpoint,std::abs(p-sign*3));
                    s.check(v == 0 && a == 0, "rest at end");
                    finished = true;
                    break;
                }
            }
            s.check(finished, "finished within six seconds");
        }
        s.metric("peak_speed",max_v,"position/s");
        s.metric("peak_acceleration",max_a,"position/s^2");
        s.metric("peak_discrete_jerk",max_j,"position/s^3");
        s.metric("max_endpoint_error",endpoint,"position");
        s.check(max_v <= 1.250001 && max_a <= 2.000001 && max_j <= 10.001 && endpoint < 1e-6, "profile limits");
    });
    s.run("Trajectory", "degenerate_and_velocity_targets", [&] {
        Class_Trajectory t;
        s.check(t.TIM_Calculate_PeriodElapsedCallback() == TRAJECTORY_UNINITIALIZED && !t.Init(1,1,0), "zero jerk");
        s.check(t.Init(1,2,10,0.005f) && !t.Reset(0,1,1) && !t.Set_Target_Position(NAN), "unreachable reset and NaN target");
        s.check(!t.Set_Target_Velocity(1.1f) && t.Set_Target_Velocity(-0.5f), "velocity bound");
        for (int i=0; i<500; ++i) t.TIM_Calculate_PeriodElapsedCallback();
        s.check(t.Get_Status() == TRAJECTORY_FINISHED && t.Get_Velocity() == -0.5f, "cruise reached");
        const double p = t.Get_Position();
        t.TIM_Calculate_PeriodElapsedCallback();
        s.check(std::abs(t.Get_Position()-p+0.0025)<2e-7, "finished velocity target keeps moving");
    });
    Class_Trajectory t;
    t.Init(1,2,10,0.001f);
    s.timing("Trajectory", "profile_tick_with_retarget_every_1000", repetitions, [&](int i){
        if (i % 1000 == 0) t.Set_Target_Position(i%2000 == 0 ? 2 : -2);
        t.TIM_Calculate_PeriodElapsedCallback();
        return t.Get_Position();
    });
}

void slope(bench::Suite &s)
{
    s.run("Slope", "rise_fall_and_reverse", [&] {
        Class_Slope f;
        f.Init(0.25f,0.5f,Slope_First_TARGET);
        const float expected[] = {0.25f,0.5f,0.75f,1,0.5f,0,-0.25f,-0.5f,-0.75f,-1,-1};
        double error = 0;
        for (int i=0; i<11; ++i) {
            f.Set_Target(i < 4 ? 1 : -1);
            f.TIM_Calculate_PeriodElapsedCallback();
            s.check(std::isfinite(f.Get_Out()), "finite slew output");
            error = std::max(error,std::abs(double(f.Get_Out()-expected[i])));
        }
        s.metric("max_schedule_error", error, "position");
        s.check(error == 0, "signed per-tick slew and exact endpoint");
        f.Set_Target(NAN);
        f.TIM_Calculate_PeriodElapsedCallback();
        s.check(f.Get_Out() == -1, "nonfinite target holds last output");
    });
    s.run("Slope", "feedback_priority_and_zero_step", [&] {
        Class_Slope f;
        f.Init(0.25f,0.5f,Slope_First_REAL);
        f.Set_Now_Real(1);
        f.Set_Target(2);
        f.TIM_Calculate_PeriodElapsedCallback();
        s.check(f.Get_Out() == 1.25f, "advance from measured point inside planning interval");
        f.Set_Increase_Value(0);
        f.Set_Now_Real(-2);
        f.TIM_Calculate_PeriodElapsedCallback();
        s.check(f.Get_Out() == 1.25f, "zero step holds plan, outside feedback ignored");
    });
    Class_Slope f;
    f.Init(0.1f,0.2f,Slope_First_TARGET);
    s.timing("Slope", "target_priority_tick", repetitions, [&](int i){
        f.Set_Target(i%64 < 32 ? 1 : -1);
        f.TIM_Calculate_PeriodElapsedCallback();
        return f.Get_Out();
    });
}
} // namespace

int main(int argc, char **argv)
{
    bench::Suite suite("test_filters_and_shaping");
    alpha_beta(suite);
    iir(suite);
    frequency(suite);
    one_euro(suite);
    polynomial(suite);
    trajectory(suite);
    slope(suite);
    return suite.finish(argc,argv);
}
