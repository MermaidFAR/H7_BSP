#include "checks.h"
#include "alg_filter_vqf.h"

typedef Class_Matrix_f32<3, 1> Vector;

static Vector vector(float x, float y, float z)
{
    const float components[3] = {x, y, z};
    return Vector(components);
}

static void stationary()
{
    Class_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    filter.Init(parameter, 0.01f, 0.01f);
    const Vector bias = vector(0.003f, -0.006f, 0.009f);
    const Vector gravity = vector(0.0f, 0.0f, 9.81f);
    float worst_norm_error = 0.0f;
    for (int i = 0; i < 4000; i++)
    {
        filter.Update_Gyro(bias);
        filter.Update_Accel(gravity);
        const float error = fabsf(filter.Get_Quaternion_6D().Get_Modulus() - 1.0f);
        check(isfinite(error), "finite quaternion");
        worst_norm_error = fmaxf(worst_norm_error, error);
        if (i == 99)
        {
            check(!filter.Get_Rest_Detected(), "rest dwell time");
        }
    }
    check(filter.Get_Rest_Detected(), "rest detected after sufficient time");
    const Vector estimate = filter.Get_Bias_Estimate();
    for (int i = 0; i < 3; i++)
    {
        close_to(estimate[i][0], bias[i][0], 0.0002f, "static bias convergence");
    }
    close_to(worst_norm_error, 0.0f, 2.0e-6f, "unit quaternion invariant");
    printf("40 s static bias [%.7f, %.7f, %.7f] rad/s, max norm error %.3g\n",
           estimate[0][0], estimate[1][0], estimate[2][0], worst_norm_error);
    filter.Update_Gyro(vector(2.0f, 0.0f, 0.0f));
    check(!filter.Get_Rest_Detected(), "angular step clears rest");
    filter.Reset();
    check(!filter.Get_Rest_Detected(), "reset clears stationary flag");
    close_to(filter.Get_Bias_Estimate().Get_Modulus(), 0.0f, 0.0f, "reset clears bias");
    close_to(filter.Get_Quaternion_6D()[0], 1.0f, 0.0f, "reset begins upright");
}

static void tilt()
{
    Class_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    parameter.Tau_Accel = 0.3f;
    parameter.Rest_Bias_Estimation_Enable = false;
    parameter.Motion_Bias_Estimation_Enable = false;
    filter.Init(parameter, 0.01f, 0.01f);
    const Vector gravity = vector(0.0f, 0.0f, 9.81f);
    const float angle = PI / 6.0f;
    const Vector tilted = vector(0.0f, 9.81f * sinf(angle), 9.81f * cosf(angle));
    for (int i = 0; i < 100; i++)
    {
        filter.Update_Accel(gravity);
    }
    filter.Update_Accel(tilted);
    check(fabsf(filter.Get_Quaternion_6D()[1]) < 0.01f, "low pass attenuates first tilt sample");
    for (int i = 0; i < 400; i++)
    {
        filter.Update_Accel(tilted);
    }
    const Class_Quaternion_f32 before = filter.Get_Quaternion_6D();
    const Vector earth = before.Get_Rotation_Matrix() * tilted;
    close_to(earth[1][0], 0.0f, 0.005f, "tilt tracking removes lateral gravity");
    close_to(earth[2][0], 9.81f, 0.005f, "tilt tracking aligns with earth vertical");
    close_to(before.Data[1], sinf(angle / 2.0f), 0.001f, "steady 30 degree roll");
    filter.Update_Accel(vector(0.0f, 0.0f, 0.0f));
    filter.Update_Accel(vector(NAN, 0.0f, 1.0f));
    filter.Update_Gyro(vector(0.0f, INFINITY, 0.0f));
    const Class_Quaternion_f32 after = filter.Get_Quaternion_6D();
    for (int i = 0; i < 4; i++)
    {
        close_to(after.Data[i], before.Data[i], 0.0f, "zero acceleration and invalid samples leave orientation unchanged");
    }
    printf("30 degree tilt: qx %.7f, earth lateral acceleration %.7f m/s2\n", before.Data[1], earth[1][0]);

    filter.Init(parameter, -1.0f, 0.0f);
    filter.Update_Gyro(vector(1.0f, 0.0f, 0.0f));
    close_to(filter.Get_Quaternion_3D()[1], sinf(0.00025f), 1.0e-8f, "nonpositive interval fallback");
}

static void small_filtered_gravity()
{
    Class_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    parameter.Motion_Bias_Estimation_Enable = false;
    parameter.Rest_Bias_Estimation_Enable = false;
    filter.Init(parameter, 0.01f, 0.01f);
    filter.Update_Accel(vector(0.0f, 0.000001f, 9.81f));
    filter.Update_Accel(vector(0.0f, 0.0f, -9.81f));
    close_to(filter.Get_Quaternion_6D()[1], sqrtf(0.5f), 1.0e-5f,
             "mean norm 5e-7 still has a valid unit direction");
}

static void cancelled_gravity()
{
    Class_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    filter.Init(parameter, 0.01f, 0.01f);
    filter.Update_Accel(vector(0.0f, 0.0f, 9.81f));
    filter.Update_Accel(vector(0.0f, 0.0f, -9.81f));
    const Class_Quaternion_f32 q = filter.Get_Quaternion_6D();
    close_to(fabsf(q.Data[0]), 1.0f, 0.0f, "zero mean has no direction for tilt correction");
    check(filter.Get_Bias_Estimate().Is_Finite(), "zero-mean observation must preserve finite gyro bias");
    check(isfinite(filter.Get_Last_Accel_Correction_Rate()), "no nonfinite correction rate");
    filter.Update_Accel(vector(0.0f, 0.0f, 9.81f));
    close_to(fabsf(filter.Get_Quaternion_6D()[0]), 1.0f, 1.0e-5f, "next observation recovers");
}

static void quaternion_division()
{
    const Class_Quaternion_f32 zero(0.0f, 0.0f, 0.0f, 0.0f);
    const Class_Quaternion_f32 one = Namespace_ALG_Quaternion::Unit_Real();
    const Class_Quaternion_f32 small(0.0001f, 0.0f, 0.0f, 0.0f);
    const Class_Quaternion_f32 quotient = one / zero;
    Class_Quaternion_f32 inplace = one;
    inplace /= zero;
    check(isnan(quotient.Data[0]) && isnan(inplace[0]) && isnan(zero.Get_Inverse()[0]),
          "zero quaternion inverse and quotients must expose invalid result");
    close_to((one / small)[0], 10000.0f, 0.01f, "small nonzero quaternion is invertible");
}

int main(int argc, char **argv)
{
    if (argc == 1)
    {
        stationary();
        tilt();
        small_filtered_gravity();
    }
    else if (argc == 2 && strcmp(argv[1], "303") == 0)
    {
        cancelled_gravity();
    }
    else if (argc == 2 && strcmp(argv[1], "304") == 0)
    {
        quaternion_division();
    }
    else if (argc == 2 && strcmp(argv[1], "308") == 0)
    {
        const Class_Quaternion_f32 x = Namespace_ALG_Quaternion::Unit_Imaginary_X();
        const Class_Quaternion_f32 y = Namespace_ALG_Quaternion::Unit_Imaginary_Y();
        const Class_Quaternion_f32 z = Namespace_ALG_Quaternion::Unit_Imaginary_Z();
        const Class_Quaternion_f32 axes[3] = {x, y, z};
        for (int axis = 0; axis < 3; axis++)
        {
            for (int component = 0; component < 4; component++)
            {
                const float expected = component == axis + 1 ? 1.0f : 0.0f;
                close_to(axes[axis].Data[component], expected, 0.0f, "Cartesian imaginary basis component");
            }
        }
        const Class_Quaternion_f32 product = x * y;
        for (int component = 0; component < 4; component++)
        {
            close_to(product.Data[component], z.Data[component], 0.0f, "Hamilton identity i*j=k");
        }
    }
    else if (argc == 2 && strcmp(argv[1], "306") == 0)
    {
        Class_Filter_VQF filter;
        Struct_VQF_Parameter parameter;
        filter.Init(parameter, NAN, INFINITY);
        filter.Update_Gyro(vector(1.0f, 0.0f, 0.0f));
        close_to(filter.Get_Quaternion_3D()[1], sinf(0.00025f), 1.0e-8f,
                 "invalid periods use the existing fallback");
        filter.Update_Accel(vector(0.0f, 0.0f, 9.81f));
        check(isfinite(filter.Get_Last_Accel_Correction_Rate()), "finite acceleration correction");
    }
    else
    {
        return 2;
    }
    return failures != 0;
}
