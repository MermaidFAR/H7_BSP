#include "checks.h"
#include "alg_pid.h"
#include "alg_filter_polynomial.h"

static void controller()
{
    Class_PID pid;
    pid.Init(0.0f, 2.0f, 0.0f, 0.0f, 3.0f, 2.0f, 0.5f);
    pid.Set_Target(10.0f);
    for (int i = 0; i < 30; i++)
    {
        pid.TIM_Calculate_PeriodElapsedCallback();
    }
    close_to(pid.Get_Integral_Error(), 1.5f, 0.0f, "anti-windup");
    close_to(pid.Get_Out(), 2.0f, 0.0f, "clamped output");
    pid.Set_Now(NAN);
    pid.TIM_Calculate_PeriodElapsedCallback();
    close_to(pid.Get_Out(), 2.0f, 0.0f, "invalid sample holds last output");
    close_to(pid.Get_Integral_Error(), 1.5f, 0.0f, "invalid sample holds integral");
    pid.Set_Now(0.0f);
    pid.Set_K_I(0.0f);
    pid.TIM_Calculate_PeriodElapsedCallback();
    close_to(pid.Get_Integral_Error(), 0.0f, 0.0f, "disabled integral clears history");
    close_to(pid.Get_Out(), 0.0f, 0.0f, "all gains zero");

    Class_PID derivative;
    derivative.Init(0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.0f, 0.1f,
                    0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_ENABLE, 1.0f);
    derivative.Set_Target(5.0f);
    derivative.TIM_Calculate_PeriodElapsedCallback();
    close_to(derivative.Get_Out(), 0.0f, 0.0f, "no derivative kick on setpoint step");
    derivative.Set_Now(1.0f);
    derivative.TIM_Calculate_PeriodElapsedCallback();
    close_to(derivative.Get_Out(), -20.0f * (1.0f - expf(-2.0f * PI * 0.1f)),
             1.0e-5f, "filtered derivative of measurement");

    Class_PID zero_dt{};
    zero_dt.Init(0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    zero_dt.Set_Target(1.0f);
    zero_dt.TIM_Calculate_PeriodElapsedCallback();
    close_to(zero_dt.Get_Out(), 0.0f, 0.0f, "no output from invalid zero interval");
}

static void polynomial()
{
    Class_Filter_Polynomial filter;
    check(filter.Init(5, 0.1f, 2), "quadratic initialization");
    for (int i = 0; i < 5; i++)
    {
        const float t = (float) i * 0.1f;
        filter.Set_Now(t * t);
        filter.TIM_Calculate_PeriodElapsedCallback();
    }
    check(filter.Get_Ready_Flag(), "full window");
    close_to(filter.Get_First_Derivative(), 0.8f, 1.0e-5f, "quadratic endpoint slope");
    close_to(filter.Get_Second_Derivative(), 2.0f, 1.0e-4f, "quadratic curvature");
    check(!filter.Init(5, NAN, 2) && filter.Get_Ready_Flag(), "invalid period preserves window");
    filter.Set_Now(NAN);
    filter.TIM_Calculate_PeriodElapsedCallback();
    check(isnan(filter.Get_Out()), "invalid sample propagates");
    filter.Reset(2.0f);
    check(!filter.Get_Ready_Flag(), "reset clears sample count");
    close_to(filter.Get_Out(), 2.0f, 0.0f, "reset aligns value");
}

int main(int argc, char **argv)
{
    if (argc == 1)
    {
        controller();
        polynomial();
    }
    else if (argc == 2 && strcmp(argv[1], "301") == 0)
    {
        Class_PID pid{};
        pid.Init(0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, -0.5f);
        pid.Set_Target(1.0f);
        pid.TIM_Calculate_PeriodElapsedCallback();
        close_to(pid.Get_Out(), 0.0f, 0.0f, "invalid negative interval must not reverse integral");
    }
    else if (argc == 2 && strcmp(argv[1], "305") == 0)
    {
        Class_Filter_IIR_First_Order filter;
        filter.Init(NAN, 100.0f);
        filter.Set_Now(1.0f);
        filter.TIM_Calculate_PeriodElapsedCallback();
        close_to(filter.Get_Out(), 1.0f, 0.0f, "invalid cutoff should bypass first-order filter");
        filter.Init(1.0f, INFINITY);
        filter.Set_Now(1.0f);
        filter.TIM_Calculate_PeriodElapsedCallback();
        filter.Set_Now(2.0f);
        filter.TIM_Calculate_PeriodElapsedCallback();
        close_to(filter.Get_Out(), 2.0f, 0.0f, "invalid sample frequency should bypass");
    }
    else
    {
        return 2;
    }
    return failures != 0;
}
