#include "alg_adrc.h"
#include "alg_dob.h"
#include "alg_eso.h"

#include <math.h>
#include <stdio.h>

static int failures;

static void check(bool value, const char *message)
{
    if (!value)
    {
        fprintf(stderr, "FAIL %s\n", message);
        ++failures;
    }
}

static void test_dob()
{
    Class_DOB_First_Order observer;
    const float dt = 0.001f;
    const float beta = -expm1f(-dt / 0.1f);
    check(!observer.Init(0.0f, 0.1f, 12.0f, dt) &&
          !observer.Init(2.0f, 0.1f, 500.0f, dt) &&
          !observer.Init(2.0f, 0.1f, 12.0f, -dt), "DOB rejects zero gain, Nyquist frequency and a negative sample period");
    check(observer.Init(2.0f, 0.1f, 12.0f, dt), "valid DOB initializes");
    float y = 0.0f;
    float open_loop = 0.0f;
    for (int i = 0; i < 1000; ++i)
    {
        const float disturbance = i < 50 ? 0.0f : 0.6f;
        const float input = -observer.Get_Out();
        y += beta * (2.0f * (input + disturbance) - y);
        open_loop += beta * (2.0f * disturbance - open_loop);
        observer.Set_Now(y);
        observer.Set_Input(input);
        observer.TIM_Calculate_PeriodElapsedCallback();
    }
    printf("DOB step=0.6 estimate=%.7f residual_y=%.7f open_loop=%.7f\n", observer.Get_Out(), y, open_loop);
    check(fabsf(observer.Get_Out() - 0.6f) < 0.002f && fabsf(y) < 0.002f && open_loop > 1.19f,
          "DOB cancels a constant input disturbance in its nominal plant");
    const float before = observer.Get_Out();
    check(!observer.Init(2.0f, NAN, 12.0f, dt) && observer.Get_Out() == before, "invalid DOB reconfiguration preserves its state");
    const float before_nan = observer.Get_Out();
    observer.Set_Now(NAN);
    observer.TIM_Calculate_PeriodElapsedCallback();
    check(observer.Get_Out() == before_nan && isfinite(observer.Get_Out()),
          "DOB preserves its finite state when given invalid feedback");
    observer.Set_Now(0.0f);
    observer.TIM_Calculate_PeriodElapsedCallback();
    check(isfinite(observer.Get_Out()), "DOB continues updating cleanly after an invalid sample");
    observer.Reset(0.0f);
    observer.TIM_Calculate_PeriodElapsedCallback();
    check(observer.Get_Out() == 0.0f, "a finite DOB reset clears the observer estimate");
}

static void test_eso()
{
    Class_ESO_First_Order first;
    Class_ESO_Second_Order second;
    check(!first.Init(0.0f, 40.0f) && !second.Init(1.0f, 0.0f) &&
          !second.Init(1.0f, 30.0f, 0.0f), "ESO validates gain, bandwidth and sample period");
    check(first.Init(-2.0f, 40.0f) && second.Init(2.0f, 40.0f), "both ESO orders accept valid signed gains");
    float speed = 0.0f;
    float position = 0.0f;
    float velocity = 0.0f;
    for (int i = 0; i < 800; ++i)
    {
        const float acceleration = i < 50 ? 0.0f : 1.5f;
        speed += 0.001f * acceleration;
        first.Set_Now(speed);
        first.Set_Input(0.0f);
        first.TIM_Calculate_PeriodElapsedCallback();
        position += 0.001f * (velocity + 0.0005f * acceleration);
        velocity += 0.001f * acceleration;
        check(second.Update(position, 0.0f), "finite second-order measurement updates");
    }
    printf("ESO step=1.5 first=%.6f second=%.6f\n", first.Get_Disturbance(), second.Get_Disturbance());
    check(fabsf(first.Get_Disturbance() - 1.5f) < 0.005f && fabsf(first.Get_Compensation() + 0.75f) < 0.005f &&
          fabsf(second.Get_Disturbance() - 1.5f) < 0.02f && fabsf(second.Get_Velocity() - velocity) < 0.01f,
          "ESO recovers injected acceleration and the correct compensation sign");
    const float previous = second.Get_Disturbance();
    check(!second.Update(INFINITY, 0.0f) && !second.Try_Reset(0.0f, NAN) && second.Get_Disturbance() == previous,
          "invalid second-order inputs preserve the last estimate");
    const float first_before = first.Get_State();
    first.Set_Now(NAN);
    first.TIM_Calculate_PeriodElapsedCallback();
    check(first.Get_State() == first_before, "invalid first-order input preserves the previous estimate");
    first.Reset(3.0f);
    check(second.Try_Reset(2.0f, -1.0f) && second.Get_Disturbance() == 0.0f && second.Get_Velocity() == -1.0f &&
          first.Get_State() == 3.0f && first.Get_Compensation() == 0.0f, "ESO resets align known state and remove the disturbance estimate");
}

static void test_adrc()
{
    Class_TD td;
    Class_LADRC_Second_Order controller;
    check(!td.Init(0.0f, 0.001f) && !controller.Init(1.0f, 40.0f, 10.0f, 0.0f, 0.001f) &&
          !controller.Init(1.0f, 40.0f, 10.0f, 5.0f, NAN), "ADRC rejects invalid bandwidth, limit or sample period");
    check(td.Init(20.0f, 0.001f) && controller.Init(2.0f, 50.0f, 12.0f, 5.0f, 0.001f),
          "tracking differentiator and controller initialize");
    check(controller.Reset(0.0f) && td.Reset(0.0f), "ADRC resets to the plant position");
    float position = 0.0f;
    float velocity = 0.0f;
    float peak = 0.0f;
    for (int i = 0; i < 1500; ++i)
    {
        check(td.Update(0.25f), "finite tracking target accepted");
        controller.Set_Ref(td.Get_Position(), td.Get_Velocity());
        const float applied = controller.Get_Out();
        const float acceleration = 2.0f * applied + (i < 400 ? 0.0f : 1.5f);
        position += 0.001f * (velocity + 0.0005f * acceleration);
        velocity += 0.001f * acceleration;
        check(controller.TIM_Calculate_PeriodElapsedCallback(position, applied), "closed-loop measurement update accepted");
        peak = fmaxf(peak, fabsf(controller.Get_Out()));
    }
    printf("LADRC reference=0.25 position=%.7f command=%.6f peak=%.6f\n", position, controller.Get_Out(), peak);
    check(fabsf(position - 0.25f) < 0.001f && fabsf(controller.Get_Out() + 0.75f) < 0.01f &&
          peak <= 5.0f && peak > 0.75f, "ADRC tracks a position step and rejects a later acceleration step within the output limit");
    const float last_td = td.Get_Position();
    check(!td.Update(INFINITY) && td.Get_Position() == last_td, "TD retains finite state after invalid input");
    check(!controller.TIM_Calculate_PeriodElapsedCallback(NAN) && controller.Get_Out() == 0.0f,
          "ADRC produces zero on invalid measurement");
    controller.Set_Ref(NAN);
    check(!controller.TIM_Calculate_PeriodElapsedCallback(position) && controller.Get_Out() == 0.0f,
          "ADRC produces zero on invalid reference");
    check(controller.Reset(1.0f) && controller.Get_Observer().Get_Z1() == 1.0f &&
          controller.Get_Observer().Get_Z3() == 0.0f && controller.Get_Out() == 0.0f,
          "ADRC reset aligns reference and observer while clearing output");
}

static void test_actuator_aware_adrc()
{
    const float dt = 0.001f;
    Class_Actuator_Lag_Model model;
    check(!model.Is_Initialized() && !model.Reset(0.0f) && !model.Update(1.0f),
          "uninitialized actuator lag model rejects reset and update");
    check(!model.Init(-0.01f, dt, 0U) && !model.Init(NAN, dt, 0U) && !model.Init(INFINITY, dt, 0U) &&
          !model.Init(0.03f, 0.0f, 0U) &&
          !model.Init(0.03f, dt, static_cast<uint16_t>(Class_Actuator_Lag_Model::MAX_DELAY_STEPS + 1U)) &&
          !model.Init(1.0e38f, 1.0e-10f, 0U),
          "actuator lag model rejects invalid time constant, period, underflow gain and delay overflow");

    // 1. Zero-lag zero-delay identity.
    check(model.Init(0.0f, dt, 0U) && model.Is_Initialized() && model.Get_Delay_Steps() == 0U,
          "zero-lag zero-delay model initializes");
    check(model.Update(2.5f) && model.Get_Output() == 2.5f && model.Get_Actuator_State() == 2.5f,
          "zero-lag zero-delay model passes command through unchanged");

    // 2. Pure 3-step transport delay.
    check(model.Init(0.0f, dt, 3U) && model.Reset(0.0f), "pure 3-step delay model initializes");
    const float seq[5] = {10.0f, 20.0f, 30.0f, 40.0f, 50.0f};
    const float expected_delayed[5] = {0.0f, 0.0f, 0.0f, 10.0f, 20.0f};
    for (int i = 0; i < 5; ++i)
    {
        check(model.Update(seq[i]) && fabsf(model.Get_Output() - expected_delayed[i]) < 1.0e-6f,
              "pure delay ring buffer aligns samples without off-by-one");
    }

    // 3. Invalid re-init and non-finite input preserve finite state.
    const float saved_out = model.Get_Output();
    const float saved_state = model.Get_Actuator_State();
    check(!model.Init(-1.0f, dt, 0U) && !model.Update(NAN) && !model.Update(INFINITY) && !model.Reset(NAN) &&
          model.Get_Output() == saved_out && model.Get_Actuator_State() == saved_state,
          "invalid actuator model reconfiguration or command preserves last finite state");

    // 4. Exact ZOH first-order exponential step response (tau = 30 ms, 30 ticks -> 1 - exp(-1)).
    check(model.Init(0.03f, dt, 0U) && model.Reset(0.0f), "first-order lag model initializes");
    for (int i = 0; i < 30; ++i)
    {
        check(model.Update(1.0f), "unit step update succeeds");
    }
    const float expected_step = 1.0f - expf(-1.0f);
    check(fabsf(model.Get_Output() - expected_step) < 1.0e-5f,
          "first-order ZOH actuator lag matches analytical exponential step");

    // 5. Closed-loop comparison under 30 ms motor lag + 5 ms measurement delay (1 kHz).
    auto run_lagged_loop = [dt](bool actuator_aware, float &rmse_out, float &final_pos_out, float &dist_est_out,
                                float &peak_dist_err_out, float &cmd_chatter_out) {
        const float tau_m = 0.03f;
        const float beta_m = -expm1f(-dt / tau_m);
        const int nd = 5;
        Class_TD td;
        Class_LADRC_Second_Order ladrc;
        Class_Actuator_Lag_Model act;
        check(td.Init(20.0f, dt) && td.Reset(0.0f) &&
              ladrc.Init(2.0f, 180.0f, 22.0f, 20.0f, dt) && ladrc.Reset(0.0f) &&
              act.Init(tau_m, dt, static_cast<uint16_t>(nd)) && act.Reset(0.0f),
              "closed-loop actuator-aware comparison modules initialize");

        float pos = 0.0f;
        float vel = 0.0f;
        float motor_u = 0.0f;
        float prev_cmd = 0.0f;
        float meas_pipe[nd] = {};
        int pipe_idx = 0;
        double sq_err_sum = 0.0;
        double sq_du_sum = 0.0;
        float peak_dist_err = 0.0f;

        for (int i = 0; i < 2000; ++i)
        {
            check(td.Update(0.25f), "comparison TD update succeeds");
            ladrc.Set_Ref(td.Get_Position(), td.Get_Velocity());

            // Exact nd-sample pure measurement delay: output pos[i - nd], store pos[i].
            const float measured = meas_pipe[pipe_idx];
            meas_pipe[pipe_idx] = pos;
            pipe_idx = (pipe_idx + 1 == nd) ? 0 : (pipe_idx + 1);

            const float eso_input = actuator_aware ? act.Get_Output() : ladrc.Get_Out();
            check(ladrc.TIM_Calculate_PeriodElapsedCallback(measured, eso_input),
                  "comparison LADRC update succeeds");

            const float cmd = ladrc.Get_Out();
            if (actuator_aware)
            {
                check(act.Update(cmd), "comparison actuator model update succeeds");
            }

            // Physical plant: first-order motor lag + constant disturbance step at t=0.5s.
            motor_u += beta_m * (cmd - motor_u);
            const float true_dist = i < 500 ? 0.0f : 1.5f;
            const float accel = 2.0f * motor_u + true_dist;
            pos += dt * (vel + 0.5f * dt * accel);
            vel += dt * accel;

            if (i >= 100)
            {
                const float err = td.Get_Position() - pos;
                const float du = cmd - prev_cmd;
                sq_err_sum += static_cast<double>(err) * static_cast<double>(err);
                sq_du_sum += static_cast<double>(du) * static_cast<double>(du);
            }
            prev_cmd = cmd;
            if (i >= 100 && i < 450)
            {
                peak_dist_err = fmaxf(peak_dist_err, fabsf(ladrc.Get_Observer().Get_Z3()));
            }
        }
        rmse_out = sqrtf(static_cast<float>(sq_err_sum / 1900.0));
        cmd_chatter_out = sqrtf(static_cast<float>(sq_du_sum / 1900.0));
        final_pos_out = pos;
        dist_est_out = ladrc.Get_Observer().Get_Z3();
        peak_dist_err_out = peak_dist_err;
    };

    float naive_rmse = 0.0f, naive_pos = 0.0f, naive_dist = 0.0f, naive_peak_false_dist = 0.0f, naive_chatter = 0.0f;
    float aa_rmse = 0.0f, aa_pos = 0.0f, aa_dist = 0.0f, aa_peak_false_dist = 0.0f, aa_chatter = 0.0f;
    run_lagged_loop(false, naive_rmse, naive_pos, naive_dist, naive_peak_false_dist, naive_chatter);
    run_lagged_loop(true, aa_rmse, aa_pos, aa_dist, aa_peak_false_dist, aa_chatter);

    printf("AA-ADRC (tau=30ms,nd=5): naive_rmse=%.6f aa_rmse=%.6f | naive_du=%.4f aa_du=%.4f | naive_false_d=%.4f aa_false_d=%.6f | aa_pos=%.6f aa_dist=%.4f\n",
           naive_rmse, aa_rmse, naive_chatter, aa_chatter, naive_peak_false_dist, aa_peak_false_dist, aa_pos, aa_dist);
    check(isfinite(aa_rmse) && fabsf(aa_pos - 0.25f) < 0.002f && fabsf(aa_dist - 1.5f) < 0.02f &&
          aa_rmse < naive_rmse && aa_chatter < naive_chatter * 0.5f &&
          aa_peak_false_dist < 1.0e-3f && naive_peak_false_dist > 5.0f,
          "actuator-aware LADRC eliminates false lag disturbance and lowers control chatter under lag+delay");
}

int main()
{
    test_dob();
    test_eso();
    test_adrc();
    test_actuator_aware_adrc();
    return failures == 0 ? 0 : 1;
}
