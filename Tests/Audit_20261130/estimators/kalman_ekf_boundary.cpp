#include "checks.h"
#include "alg_filter_ekf.h"
#include "alg_filter_kalman.h"

typedef Class_Matrix_f32<1, 1> Scalar;
typedef Class_Matrix_f32<2, 1> Pair;
typedef Class_Matrix_f32<2, 2> Square;

static Scalar scalar(float value)
{
    Scalar result;
    result[0][0] = value;
    return result;
}

static Scalar state(const Scalar &x, const Scalar &u, float dt)
{
    return x + dt * u;
}

static Scalar identity_jacobian(const Scalar &, const Scalar &, float)
{
    return scalar(1.0f);
}

static Scalar measurement(const Scalar &x, float)
{
    return x;
}

static Scalar observation_jacobian(const Scalar &, float)
{
    return scalar(1.0f);
}

static void linear_filter()
{
    Class_Filter_Kalman<2, 1, 1> filter;
    Square a = Namespace_ALG_Matrix::Identity<2, 2>();
    a[0][1] = 1000.0f;
    const Pair b;
    Class_Matrix_f32<1, 2> h;
    h[0][0] = 1.0f;
    const Square q;
    const Square p = Namespace_ALG_Matrix::Identity<2, 2>();
    Pair initial;
    initial[1][0] = 1.0f;
    filter.Init(a, b, h, q, scalar(1.0f), p, initial);
    filter.TIM_Predict_PeriodElapsedCallback();
    close_to(filter.Vector_X[0][0], 1000.0f, 0.0f, "first prediction");
    filter.TIM_Predict_PeriodElapsedCallback();
    close_to(filter.Vector_X[0][0], 2000.0f, 0.0f, "missing measurement keeps propagation");
    close_to(filter.Matrix_P[0][0], 4000001.0f, 0.0f, "open-loop covariance");
    filter.Vector_Z = scalar(2001.0f);
    check(filter.TIM_Update_PeriodElapsedCallback(), "well-conditioned innovation");
    close_to(filter.Vector_X[0][0], 2001.0f, 0.001f, "posterior position");
    check(filter.Matrix_P.Is_Finite(), "finite Joseph update");
    close_to(filter.Matrix_P[0][1], filter.Matrix_P[1][0], 1.0e-7f, "symmetric covariance");
    const float determinant = filter.Matrix_P[0][0] * filter.Matrix_P[1][1] -
                              filter.Matrix_P[0][1] * filter.Matrix_P[1][0];
    check(filter.Matrix_P[0][0] > 0.0f && determinant > 0.0f, "positive definite covariance");
    filter.Init(a, b, h, q, scalar(0.0f), q, initial);
    filter.TIM_Predict_PeriodElapsedCallback();
    check(!filter.TIM_Update_PeriodElapsedCallback(), "singular innovation rejected");
    close_to(filter.Vector_X[0][0], 1000.0f, 0.0f, "reinitialized state kept on failure");
    close_to(filter.Matrix_K[0][0], 0.0f, 0.0f, "gain cleared");
    close_to(filter.Matrix_P[0][0], 0.0f, 0.0f, "prior covariance kept on failure");

    Square singular;
    singular[0][0] = 1.0f;
    singular[1][0] = 2.0f;
    bool success = true;
    const Square inverse = singular.Get_Inverse(&success);
    check(!success && inverse.Is_Finite() && inverse[0][0] == 0.0f, "matrix inverse reports failure");
}

static void extended_filter()
{
    Class_Filter_EKF<1, 1, 1> filter;
    filter.Init(scalar(1.0f), scalar(1.0f), scalar(1.0f), scalar(2.0f), scalar(3.0f));
    filter.TIM_Predict_PeriodElapsedCallback();
    check(!filter.TIM_Update_PeriodElapsedCallback(), "unbound model rejects update");
    close_to(filter.Vector_X[0][0], 2.0f, 0.0f, "initial value before binding");
    filter.Config_Nonlinear_State_Model(state, identity_jacobian, identity_jacobian);
    filter.Config_Nonlinear_Measurement_Model(measurement, observation_jacobian, observation_jacobian);
    filter.Set_D_T(1000.0f);
    filter.TIM_Predict_PeriodElapsedCallback();
    filter.TIM_Predict_PeriodElapsedCallback();
    close_to(filter.Vector_X[0][0], 6002.0f, 0.0f, "large step and skipped correction");
    close_to(filter.Matrix_P[0][0], 3.0f, 0.0f, "noise propagation");
    filter.Vector_Z = scalar(6006.0f);
    check(filter.TIM_Update_PeriodElapsedCallback(), "EKF normal correction");
    close_to(filter.Vector_X[0][0], 6005.0f, 0.0f, "scalar posterior mean");
    close_to(filter.Matrix_P[0][0], 0.75f, 0.0f, "scalar posterior variance");
    filter.Init(scalar(0.0f), scalar(0.0f), scalar(0.0f), scalar(7.0f), scalar(0.0f));
    filter.TIM_Predict_PeriodElapsedCallback();
    check(!filter.TIM_Update_PeriodElapsedCallback(), "EKF singular innovation rejected");
    close_to(filter.Vector_X[0][0], 7.0f, 0.0f, "EKF reinitialization and failed correction");
    close_to(filter.Matrix_K[0][0], 0.0f, 0.0f, "EKF failed correction clears K");
    close_to(filter.Matrix_P[0][0], 0.0f, 0.0f, "EKF failed correction retains P");
}

int main(int argc, char **argv)
{
    if (argc == 1)
    {
        linear_filter();
        extended_filter();
    }
    else if (argc == 2 && strcmp(argv[1], "302") == 0)
    {
        Class_Filter_EKF<1, 1, 1> filter;
        filter.Init(scalar(1.0f), scalar(1.0f), scalar(2.0f), scalar(7.0f));
        filter.Config_Nonlinear_Measurement_Model(measurement, observation_jacobian, observation_jacobian);
        filter.TIM_Predict_PeriodElapsedCallback();
        check(!filter.TIM_Update_PeriodElapsedCallback(), "no state model means no usable prediction");
        close_to(filter.Vector_X[0][0], 7.0f, 0.0f, "incomplete binding must retain initial state");
        close_to(filter.Matrix_P[0][0], 2.0f, 0.0f, "incomplete binding must retain uncertainty");
    }
    else if (argc == 2 && strcmp(argv[1], "307") == 0)
    {
        Class_Filter_EKF<1, 1, 1> filter;
        filter.Init(scalar(0.0f), scalar(1.0f), scalar(1.0f), scalar(2.0f), scalar(3.0f));
        filter.Config_Nonlinear_State_Model(state, identity_jacobian, identity_jacobian);
        filter.Set_D_T(0.5f);
        filter.Set_D_T(NAN);
        filter.TIM_Predict_PeriodElapsedCallback();
        close_to(filter.Vector_X[0][0], 3.5f, 0.0f, "invalid period preserves last valid EKF step");
    }
    else
    {
        return 2;
    }
    return failures != 0;
}
