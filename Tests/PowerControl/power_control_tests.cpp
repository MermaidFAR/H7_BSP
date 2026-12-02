#include "power_control.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int checks;
static int failures;

static void Check(bool condition, const char *label)
{
    checks++;
    if (!condition)
    {
        failures++;
        printf("FAIL: %s\n", label);
    }
}

static void Near(float actual, double expected, double tolerance, const char *label)
{
    Check(isfinite(actual) && fabs(actual - expected) <= tolerance, label);
}

static PowerControlConfig_t Config(bool identify)
{
    PowerControlConfig_t config = {};
    config.motor_count = 1;
    config.static_power_w = 2.0f;
    config.friction_coefficient = 0.1f;
    config.copper_coefficient = 0.4f;
    config.reserve_power_w = 0.0f;
    config.enable_rls = identify;
    config.rls_forgetting_factor = 1.0f;
    config.rls_initial_covariance = 100.0f;
    config.friction_coefficient_max = 2.0f;
    config.copper_coefficient_max = 2.0f;
    return config;
}

static void Limit()
{
    PowerControl control;
    PowerControlConfig_t config = Config(false);
    Check(control.Init(&config), "init");
    PowerControlInput_t input = {};
    input.desired_torque_nm[0] = 1.0f;
    input.speed_rad_s[0] = 10.0f;
    input.power_limit_w = 20.0f;
    Check(control.Set_Input(&input), "input");
    Check(control.TIM_Calculate_PeriodElapsedCallback(), "calculate unrestricted");
    PowerControlOutput_t out = control.Get_Output();
    Near(out.scale, 1.0, 0.0, "unrestricted scale");
    Near(out.estimated_power_w, 13.4, 0.00001, "unrestricted power");
    Check(!out.limited, "unrestricted flag");
    Check(!control.TIM_Calculate_PeriodElapsedCallback(), "stale input not reused");
    Near(control.Get_Output().torque_nm[0], 0.0, 0.0, "stale input clears torque");

    input.power_limit_w = 8.0f;
    Check(control.Set_Input(&input), "input limited");
    Check(control.TIM_Calculate_PeriodElapsedCallback(), "calculate limited");
    out = control.Get_Output();
    Check(out.limited && out.scale > 0.0f && out.scale < 1.0f, "limited scale range");
    Near(out.torque_nm[0], out.scale, 0.000001, "output scaled torque");
    Near(out.estimated_power_w, 8.0, 0.00002, "quadratic budget solution");

    input.power_limit_w = 2.5f;
    Check(control.Set_Input(&input), "input below baseline");
    Check(control.TIM_Calculate_PeriodElapsedCallback(), "calculate below baseline");
    out = control.Get_Output();
    Near(out.scale, 0.0, 0.0, "zero commanded torque");
    Near(out.torque_nm[0], 0.0, 0.0, "zero output torque");
    Near(out.estimated_power_w, 3.0, 0.00001, "baseline cannot be removed by torque scaling");
    Check(out.budget_below_baseline, "unachievable budget indicated");

    input.desired_torque_nm[0] = -2.0f;
    input.power_limit_w = 20.0f;
    Check(control.Set_Input(&input), "braking input");
    Check(control.TIM_Calculate_PeriodElapsedCallback(), "braking calculation");
    out = control.Get_Output();
    Near(out.estimated_power_w, 4.6, 0.00001, "braking gives no assumed regenerative credit");

    config = Config(false);
    config.motor_count = 4;
    config.static_power_w = 0.0f;
    config.friction_coefficient = 0.0f;
    config.copper_coefficient = 1.0f;
    config.reserve_power_w = 5.0f;
    Check(control.Init(&config), "four motor init");
    input = {};
    for (int i = 0; i < 4; i++)
    {
        input.desired_torque_nm[i] = 1.0f;
    }
    input.power_limit_w = 7.0f;
    Check(control.Set_Input(&input), "four motor input");
    Check(control.TIM_Calculate_PeriodElapsedCallback(), "four motor calculation");
    out = control.Get_Output();
    Near(out.scale, sqrt(0.5), 0.000001, "four motor quadratic scale");
    Near(out.estimated_power_w, 2.0, 0.000001, "reserve held from power budget");
    for (int i = 0; i < 4; i++)
    {
        Near(out.torque_nm[i], sqrt(0.5), 0.000001, "four outputs limited equally");
    }
}

static void Identification()
{
    PowerControl control;
    PowerControlConfig_t config = Config(true);
    Check(control.Init(&config), "RLS init");
    for (int i = 0; i < 300; i++)
    {
        const float torque[1] = {0.3f + (i % 7) * 0.19f};
        const float speed[1] = {3.0f + (i % 11) * 1.7f};
        const float measured = 2.0f + torque[0] * speed[0] +
                               0.3f * speed[0] + 0.8f * torque[0] * torque[0];
        Check(control.Update_Identification(measured, torque, speed), "valid RLS sample");
    }
    float friction = 0.0f;
    float copper = 0.0f;
    Check(control.Get_Model_Coefficients(&friction, &copper), "get RLS model");
    Near(friction, 0.3, 0.001, "friction converges");
    Near(copper, 0.8, 0.001, "copper converges");

    const float torque[1] = {1.0f};
    const float speed[1] = {5.0f};
    Check(!control.Update_Identification(NAN, torque, speed), "nonfinite measurement rejected");
    Check(!control.Update_Identification(0.0f, torque, speed), "negative residual rejected");
    const float braking[1] = {-1.0f};
    Check(!control.Update_Identification(10.0f, braking, speed), "braking sample rejected");
    Check(!control.Update_Identification(10000.0f, torque, speed), "out-of-range model rejected");
    float after_friction = 0.0f;
    float after_copper = 0.0f;
    Check(control.Get_Model_Coefficients(&after_friction, &after_copper), "get unchanged model");
    Near(after_friction, friction, 0.0, "bad sample preserves friction");
    Near(after_copper, copper, 0.0, "bad sample preserves copper");

    control.Reset_Identification();
    Check(control.Get_Model_Coefficients(&friction, &copper), "get reset model");
    Near(friction, config.friction_coefficient, 0.0, "friction reset");
    Near(copper, config.copper_coefficient, 0.0, "copper reset");

    PowerControl fresh;
    Check(fresh.Init(&config), "fresh reference after explicit reset");
    const float next_power = 2.0f + 5.0f + 0.3f * 5.0f + 0.8f;
    Check(control.Update_Identification(next_power, torque, speed), "first sample after reset");
    Check(fresh.Update_Identification(next_power, torque, speed), "first sample of reference");
    Check(control.Get_Model_Coefficients(&friction, &copper) &&
              fresh.Get_Model_Coefficients(&after_friction, &after_copper),
          "read both models after first sample");
    Near(friction, after_friction, 0.0, "reset restores original estimator friction");
    Near(copper, after_copper, 0.0, "reset restores original estimator copper");
}

static float Measured_Power(float speed, float torque, float friction, float copper)
{
    return 1.0f + torque * speed + friction * speed + copper * torque * torque;
}

static void Run_Sustained_Identification(float forgetting, bool alternate_from_start,
                                         double prediction_tolerance)
{
    PowerControl control;
    PowerControlConfig_t config = Config(true);
    config.static_power_w = 1.0f;
    config.copper_coefficient = 0.2f;
    config.rls_initial_covariance = 1.0f;
    config.rls_forgetting_factor = forgetting;
    Check(control.Init(&config), "sustained identification init");

    int first_rejection = 0;
    int accepted_before = 0;
    int accepted_after = 0;
    for (int sample = 1; sample <= 10500; ++sample)
    {
        const bool after_switch = sample > 10000;
        const bool second_point = (alternate_from_start || after_switch) && sample % 2 == 0;
        const float speed = second_point ? 5.0f : 10.0f;
        const float torque = second_point ? 2.0f : 1.0f;
        const float watts = Measured_Power(speed, torque, after_switch ? 0.15f : 0.1f,
                                           after_switch ? 0.3f : 0.2f);
        if (control.Update_Identification(watts, &torque, &speed))
        {
            if (after_switch)
                ++accepted_after;
            else
                ++accepted_before;
        }
        else if (first_rejection == 0)
        {
            first_rejection = sample;
        }
    }
    Check(accepted_before == 10000, "initial operating samples accepted");
    Check(accepted_after == 500, "new operating samples accepted");

    PowerControlInput_t input = {};
    input.desired_torque_nm[0] = 1.5f;
    input.speed_rad_s[0] = 8.0f;
    input.power_limit_w = 100.0f;
    Check(control.Set_Input(&input) && control.TIM_Calculate_PeriodElapsedCallback(),
          "held-out power prediction");
    const auto predicted = control.Get_Output();
    Check(!predicted.limited, "held-out input fits budget");
    const float expected = Measured_Power(8.0f, 1.5f, 0.15f, 0.3f);
    Near(predicted.estimated_power_w, expected, prediction_tolerance,
         "held-out power after change");
    printf("lambda=%.3f alternating=%d first_rejection=%d accepted=%d/10000 + %d/500 "
           "held_out_error_w=%.6f\n", (double)forgetting, (int)alternate_from_start,
           first_rejection, accepted_before, accepted_after,
           fabs((double)predicted.estimated_power_w - expected));
}

static void Sustained_Identification()
{
    Run_Sustained_Identification(0.99f, false, 0.02);
    Run_Sustained_Identification(0.99f, true, 0.02);
    // With no forgetting, old operating samples continue to influence the estimate.
    Run_Sustained_Identification(1.0f, false, 0.22);
}

static void Invalid()
{
    PowerControl control;
    PowerControlConfig_t config = Config(false);
    config.motor_count = 0;
    Check(!control.Init(&config), "zero motor count rejected");
    config = Config(false);
    Check(control.Init(&config), "valid init after failure");
    PowerControlInput_t input = {};
    input.desired_torque_nm[0] = 1.0f;
    input.speed_rad_s[0] = 2.0f;
    input.power_limit_w = 10.0f;
    Check(control.Set_Input(&input), "valid input");
    Check(control.TIM_Calculate_PeriodElapsedCallback(), "valid calculate");
    const PowerControlOutput_t before = control.Get_Output();
    input.desired_torque_nm[0] = NAN;
    Check(!control.Set_Input(&input), "nonfinite torque rejected");
    Check(!control.TIM_Calculate_PeriodElapsedCallback(), "invalid input cannot calculate");
    const PowerControlOutput_t after = control.Get_Output();
    Check(before.torque_nm[0] != 0.0f, "previous command was nonzero");
    Near(after.torque_nm[0], 0.0, 0.0, "invalid input clears output");
    config = Config(true);
    config.rls_forgetting_factor = 0.0f;
    Check(!control.Init(&config), "invalid RLS config rejected");
    input.desired_torque_nm[0] = 1.0f;
    Check(control.Set_Input(&input), "old valid config survives failed reinit");
    Check(control.TIM_Calculate_PeriodElapsedCallback(), "old valid config still calculates");
}

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        return 2;
    }
    if (strcmp(argv[1], "limit") == 0)
    {
        Limit();
    }
    else if (strcmp(argv[1], "identification") == 0)
    {
        Identification();
    }
    else if (strcmp(argv[1], "invalid") == 0)
    {
        Invalid();
    }
    else if (strcmp(argv[1], "sustained_identification") == 0)
    {
        Sustained_Identification();
    }
    else
    {
        return 2;
    }
    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
