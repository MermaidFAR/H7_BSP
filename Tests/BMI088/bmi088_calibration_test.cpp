#include "bsp_bmi088.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <math.h>

unsigned interrupt_mask = 0;
const float GRAVITY_ACCELERATION = 9.8015f;

Struct_SPI_Manage_Object SPI2_Manage_Object = {};

bool Class_BMI088_Accel::Init(bool heater_enable)
{
    Set_Heater_Enable(heater_enable);
    return true;
}

bool Class_BMI088_Gyro::Init()
{
    return true;
}

static Struct_BMI088_Gyro_Sample next_gyro_sample = {};
static bool next_gyro_ready = false;

bool Class_BMI088_Gyro::Pop_Sample(Struct_BMI088_Gyro_Sample &sample)
{
    if (!next_gyro_ready)
    {
        return false;
    }
    sample = next_gyro_sample;
    next_gyro_ready = false;
    return true;
}

static void expect(bool condition, const char *message)
{
    if (!condition)
    {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

static bool near_f(float actual, float expected, float tol)
{
    return isfinite(actual) && fabsf(actual - expected) <= tol;
}

class Test_BMI088 : public Class_BMI088
{
  public:
    void Start_For_Test(bool heater_enable)
    {
        expect(Init(), "BMI088 initialization failed");
        BMI088_Accel.Set_Heater_Enable(heater_enable);
    }

    float Raw_VQF_Yaw() const
    {
        return Filter_VQF.Get_Quaternion_6D().Get_Euler_Angle()[0][0];
    }

    void Step(uint64_t timestamp_us,
              const Class_Matrix_f32<3, 1> &raw_gyro,
              const Class_Matrix_f32<3, 1> &raw_accel,
              bool fuse_accel,
              bool gyro_valid = true)
    {
        test_now_us = timestamp_us;
        next_gyro_sample = {};
        next_gyro_sample.Timestamp_Us = timestamp_us;
        next_gyro_sample.Gyro_Rad_S[0] = raw_gyro[0][0];
        next_gyro_sample.Gyro_Rad_S[1] = raw_gyro[1][0];
        next_gyro_sample.Gyro_Rad_S[2] = raw_gyro[2][0];
        next_gyro_sample.Valid = gyro_valid ? 1 : 0;
        next_gyro_ready = true;

        Vector_Pending_Accel = raw_accel;
        Pending_Accel_Timestamp = fuse_accel ? timestamp_us : timestamp_us + 1000;
        Pending_Accel_Valid = true;
        Accel_Observation_Pending = true;

        Calculate();
    }
};

static Class_Matrix_f32<3, 1> Vec3(float x, float y, float z)
{
    Class_Matrix_f32<3, 1> v;
    v[0][0] = x;
    v[1][0] = y;
    v[2][0] = z;
    return v;
}

static void test_default_identity()
{
    Test_BMI088 imu;
    const Class_Matrix_f32<3, 3> mount = imu.Get_Mount_Rotation();
    const Class_Matrix_f32<3, 1> gyro_offset = imu.Get_Fixed_Gyro_Offset();
    for (uint32_t r = 0; r < 3; r++)
    {
        expect(near_f(gyro_offset[r][0], 0.0f, 1.0e-7f), "default gyro offset must be zero");
        for (uint32_t c = 0; c < 3; c++)
        {
            const float expected = r == c ? 1.0f : 0.0f;
            expect(near_f(mount[r][c], expected, 1.0e-7f), "default mount rotation must be identity");
            expect(near_f(imu.Get_Calibration().Accel_Affine[r * 3 + c], expected, 1.0e-7f),
                   "default accel affine must be identity");
        }
        expect(near_f(imu.Get_Calibration().Accel_Bias_G[r], 0.0f, 1.0e-7f),
               "default accel bias must be zero");
    }

    // Even with heater enabled, default calibration must not distort flat upright gravity.
    imu.Start_For_Test(true);
    imu.Step(1000, Vec3(0.0f, 0.0f, 0.0f), Vec3(0.0f, 0.0f, GRAVITY_ACCELERATION), true);

    const Class_Matrix_f32<3, 1> euler = imu.Get_Euler_Angle();
    const Class_Matrix_f32<3, 1> accel_body = imu.Get_Accel_Body();
    expect(near_f(imu.Get_Accel_Norm(), GRAVITY_ACCELERATION, 1.0e-4f), "upright accel norm distorted");
    expect(near_f(euler[0][0], 0.0f, 1.0e-4f), "upright yaw must be 0");
    expect(near_f(euler[1][0], 0.0f, 1.0e-4f), "upright pitch must be 0");
    expect(near_f(euler[2][0], 0.0f, 1.0e-4f), "upright roll must be 0");
    expect(near_f(accel_body[0][0], 0.0f, 1.0e-4f) &&
               near_f(accel_body[1][0], 0.0f, 1.0e-4f) &&
               near_f(accel_body[2][0], 0.0f, 1.0e-4f),
           "stationary linear accel must be zero");

    // Upside-down raw gravity must also preserve exact 1g norm and zero pitch without fixed roll bias.
    Test_BMI088 inverted;
    inverted.Start_For_Test(true);
    inverted.Step(1000, Vec3(0.0f, 0.0f, 0.0f), Vec3(0.0f, 0.0f, -GRAVITY_ACCELERATION), true);
    const Class_Matrix_f32<3, 1> inv_euler = inverted.Get_Euler_Angle();
    expect(near_f(inverted.Get_Accel_Norm(), GRAVITY_ACCELERATION, 1.0e-4f), "inverted accel norm distorted");
    expect(near_f(inv_euler[1][0], 0.0f, 1.0e-4f), "inverted pitch must be 0");
    expect(near_f(fabsf(inv_euler[2][0]), PI, 1.0e-4f), "inverted roll must be +-pi");
}

static void test_calibration_independent_of_heater()
{
    Test_BMI088 imu;
    Struct_BMI088_Calibration cal;
    cal.Accel_Affine[0] = 1.02f;
    cal.Accel_Affine[4] = 0.98f;
    cal.Accel_Affine[8] = 1.01f;
    cal.Accel_Bias_G[0] = -0.02f;
    cal.Accel_Bias_G[1] = 0.01f;
    cal.Accel_Bias_G[2] = -0.01f;
    cal.Gyro_Zero_Offset[0] = -0.01f;
    cal.Gyro_Zero_Offset[1] = 0.02f;
    cal.Gyro_Zero_Offset[2] = -0.03f;
    expect(imu.Set_Calibration(cal), "valid calibration should be accepted");

    // Heater disabled: calibration must still take effect.
    imu.Start_For_Test(false);
    const Class_Matrix_f32<3, 1> raw_accel = Vec3(
        0.02f / 1.02f * GRAVITY_ACCELERATION,
        -0.01f / 0.98f * GRAVITY_ACCELERATION,
        (1.0f + 0.01f) / 1.01f * GRAVITY_ACCELERATION);
    const Class_Matrix_f32<3, 1> raw_gyro = Vec3(0.01f, -0.02f, 0.03f);
    imu.Step(1000, raw_gyro, raw_accel, true);

    const Class_Matrix_f32<3, 1> accel_out = imu.Get_Original_Accel();
    const Class_Matrix_f32<3, 1> gyro_out = imu.Get_Fixed_Corrected_Gyro();
    expect(near_f(accel_out[0][0], 0.0f, 1.0e-4f), "calibrated accel x mismatch");
    expect(near_f(accel_out[1][0], 0.0f, 1.0e-4f), "calibrated accel y mismatch");
    expect(near_f(accel_out[2][0], GRAVITY_ACCELERATION, 1.0e-4f), "calibrated accel z mismatch");
    expect(near_f(gyro_out[0][0], 0.0f, 1.0e-6f) &&
               near_f(gyro_out[1][0], 0.0f, 1.0e-6f) &&
               near_f(gyro_out[2][0], 0.0f, 1.0e-6f),
           "calibrated gyro mismatch");

    // Invalid gyro frame must not receive zero offset addition.
    imu.Step(1500, Vec3(40.0f, 0.0f, 0.0f), raw_accel, false, false);
    expect(near_f(imu.Get_Fixed_Corrected_Gyro()[0][0], 40.0f, 1.0e-5f),
           "invalid gyro frame should not add offset");
}

static void test_mount_rotation_upside_down()
{
    Test_BMI088 imu;
    const float flip_x_180[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, -1.0f, 0.0f,
        0.0f, 0.0f, -1.0f};
    expect(imu.Set_Mount_Rotation(Class_Matrix_f32<3, 3>(flip_x_180)),
           "180-deg X mount rotation should be accepted");

    Struct_BMI088_VQF_Config vqf_cfg;
    vqf_cfg.Parameter.Motion_Bias_Estimation_Enable = false;
    vqf_cfg.Parameter.Rest_Bias_Estimation_Enable = false;
    imu.Set_VQF_Config(vqf_cfg);
    imu.Start_For_Test(false);

    // Physical board is mounted upside down: level robot measures (0, 0, -g) in sensor frame.
    // Slightly tilted sensor residual (-0.1, +0.2, -9.8) would cause non-zero yaw without R_mount;
    // with R_mount, body gravity is (-0.1, -0.2, +9.8) -> near-zero yaw!
    const Class_Matrix_f32<3, 1> sensor_accel = Vec3(0.0f, 0.0f, -GRAVITY_ACCELERATION);
    imu.Step(1000, Vec3(0.0f, 0.0f, 0.0f), sensor_accel, true);
    Class_Matrix_f32<3, 1> euler = imu.Get_Euler_Angle();
    expect(near_f(euler[0][0], 0.0f, 1.0e-4f), "mounted upside-down reset yaw must be 0");
    expect(near_f(euler[1][0], 0.0f, 1.0e-4f), "mounted upside-down pitch must be 0");
    expect(near_f(euler[2][0], 0.0f, 1.0e-4f), "mounted upside-down roll must be 0");

    // Robot rotates CCW around body +Z at +0.5 rad/s -> upside-down sensor sees -0.5 rad/s on sensor Z.
    uint64_t t_us = 1000;
    for (uint32_t i = 0; i < 100; i++)
    {
        t_us += 500;
        imu.Step(t_us, Vec3(0.0f, 0.0f, -0.5f), sensor_accel, (i % 8) == 7);
    }
    euler = imu.Get_Euler_Angle();
    expect(near_f(euler[0][0], 0.025f, 1.0e-3f), "mounted upside-down yaw integration sign/magnitude wrong");
    expect(near_f(euler[1][0], 0.0f, 1.0e-4f), "mounted upside-down pitch drifted during pure yaw");
    expect(near_f(euler[2][0], 0.0f, 1.0e-4f), "mounted upside-down roll drifted during pure yaw");
}

static void test_mount_rotation_tilted_dynamic()
{
    // Arbitrary 3D mounting rotation R_mount (sensor -> body) plus sensor-frame calibration.
    const Class_Matrix_f32<3, 3> r_mount =
        Namespace_ALG_Matrix::From_Euler_Angle(0.52f, -0.35f, 0.26f);
    const Class_Matrix_f32<3, 3> r_mount_t = r_mount.Get_Transpose();

    Struct_BMI088_Calibration cal;
    cal.Accel_Affine[0] = 1.01f;
    cal.Accel_Affine[4] = 0.99f;
    cal.Accel_Affine[8] = 1.02f;
    cal.Accel_Bias_G[0] = 0.015f;
    cal.Accel_Bias_G[1] = -0.01f;
    cal.Accel_Bias_G[2] = 0.005f;
    cal.Gyro_Zero_Offset[0] = -0.02f;
    cal.Gyro_Zero_Offset[1] = 0.01f;
    cal.Gyro_Zero_Offset[2] = 0.015f;

    Struct_BMI088_VQF_Config vqf_cfg;
    vqf_cfg.Parameter.Motion_Bias_Estimation_Enable = false;
    vqf_cfg.Parameter.Rest_Bias_Estimation_Enable = false;

    // Verify both configuration orders (Calibration then Mount, Mount then Calibration) match.
    Test_BMI088 imu_a;
    Test_BMI088 imu_b;
    imu_a.Set_VQF_Config(vqf_cfg);
    imu_b.Set_VQF_Config(vqf_cfg);
    expect(imu_a.Set_Calibration(cal), "imu_a Set_Calibration failed");
    expect(imu_a.Set_Mount_Rotation(r_mount), "imu_a Set_Mount_Rotation failed");
    expect(imu_b.Set_Mount_Rotation(r_mount), "imu_b Set_Mount_Rotation failed");
    expect(imu_b.Set_Calibration(cal), "imu_b Set_Calibration failed");
    imu_a.Start_For_Test(false);
    imu_b.Start_For_Test(false);

    // Pure body-frame pitch rotation at +0.5 rad/s for 0.5 s (final pitch = +0.25 rad, roll = 0, yaw = 0).
    const Class_Matrix_f32<3, 1> omega_body = Vec3(0.0f, 0.5f, 0.0f);
    const Class_Matrix_f32<3, 1> omega_sensor_true = r_mount_t * omega_body;
    const Class_Matrix_f32<3, 1> raw_gyro =
        omega_sensor_true - Class_Matrix_f32<3, 1>(cal.Gyro_Zero_Offset);

    uint64_t t_us = 1000;
    for (uint32_t step = 0; step <= 1000; step++)
    {
        const float pitch = 0.5f * ((float) step * 0.0005f);
        const Class_Matrix_f32<3, 3> r_wb =
            Namespace_ALG_Matrix::From_Euler_Angle(0.0f, pitch, 0.0f);
        const Class_Matrix_f32<3, 1> g_body =
            r_wb.Get_Transpose() * Vec3(0.0f, 0.0f, GRAVITY_ACCELERATION);
        const Class_Matrix_f32<3, 1> g_sensor_cal = r_mount_t * g_body;
        const Class_Matrix_f32<3, 1> raw_accel = Vec3(
            (g_sensor_cal[0][0] - cal.Accel_Bias_G[0] * GRAVITY_ACCELERATION) / cal.Accel_Affine[0],
            (g_sensor_cal[1][0] - cal.Accel_Bias_G[1] * GRAVITY_ACCELERATION) / cal.Accel_Affine[4],
            (g_sensor_cal[2][0] - cal.Accel_Bias_G[2] * GRAVITY_ACCELERATION) / cal.Accel_Affine[8]);

        const bool fuse_accel = (step % 8) == 0;
        const Class_Matrix_f32<3, 1> step_gyro = step == 0 ? (Vec3(0.0f, 0.0f, 0.0f) - Class_Matrix_f32<3, 1>(cal.Gyro_Zero_Offset)) : raw_gyro;
        imu_a.Step(t_us, step_gyro, raw_accel, fuse_accel);
        imu_b.Step(t_us, step_gyro, raw_accel, fuse_accel);
        t_us += 500;
    }

    const Class_Matrix_f32<3, 1> euler_a = imu_a.Get_Euler_Angle();
    const Class_Matrix_f32<3, 1> euler_b = imu_b.Get_Euler_Angle();
    const Class_Matrix_f32<3, 1> accel_body = imu_a.Get_Accel_Body();
    expect(near_f(euler_a[0][0], 0.0f, 2.0e-3f), "tilted mount caused yaw coupling");
    expect(near_f(euler_a[1][0], 0.25f, 2.0e-3f), "tilted mount pitch tracking wrong");
    expect(near_f(euler_a[2][0], 0.0f, 2.0e-3f), "tilted mount caused roll coupling");
    expect(near_f(euler_a[0][0], euler_b[0][0], 1.0e-6f) &&
               near_f(euler_a[1][0], euler_b[1][0], 1.0e-6f) &&
               near_f(euler_a[2][0], euler_b[2][0], 1.0e-6f),
           "configuration order must not affect attitude output");
    expect(near_f(accel_body[0][0], 0.0f, 2.0e-2f) &&
               near_f(accel_body[1][0], 0.0f, 2.0e-2f) &&
               near_f(accel_body[2][0], 0.0f, 2.0e-2f),
           "body linear acceleration residual should be near zero");
}

static void test_api_validation()
{
    Test_BMI088 imu;

    // Reject reflection (det = -1, left-handed single-axis flip).
    const float reflection[9] = {
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, -1.0f};
    expect(!imu.Set_Mount_Rotation(Class_Matrix_f32<3, 3>(reflection)),
           "reflection matrix must be rejected");

    // Reject non-orthogonal / scaled matrix (including legacy 0.9845 det matrix).
    const float non_ortho[9] = {
        2.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f};
    expect(!imu.Set_Mount_Rotation(Class_Matrix_f32<3, 3>(non_ortho)),
           "scaled matrix must be rejected");

    const float sheared[9] = {
        1.0f, 0.1f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f};
    expect(!imu.Set_Mount_Rotation(Class_Matrix_f32<3, 3>(sheared)),
           "sheared matrix with det=1 must be rejected");

    float nan_mat[9] = {
        NAN, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f};
    expect(!imu.Set_Mount_Rotation(Class_Matrix_f32<3, 3>(nan_mat)),
           "NaN mount rotation must be rejected");

    // Reject singular, reflected, or NaN calibration.
    Struct_BMI088_Calibration bad_cal;
    bad_cal.Accel_Affine[0] = 0.0f;
    expect(!imu.Set_Calibration(bad_cal), "singular accel affine must be rejected");

    bad_cal = Struct_BMI088_Calibration();
    bad_cal.Accel_Affine[8] = -1.0f;
    expect(!imu.Set_Calibration(bad_cal), "reflected accel affine must be rejected");

    bad_cal = Struct_BMI088_Calibration();
    bad_cal.Gyro_Zero_Offset[2] = INFINITY;
    expect(!imu.Set_Calibration(bad_cal), "Inf gyro offset must be rejected");

    // Valid setting followed by post-Init rejection must preserve previous valid state.
    const float rot_z_90[9] = {
        0.0f, -1.0f, 0.0f,
        1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f};
    expect(imu.Set_Mount_Rotation(Class_Matrix_f32<3, 3>(rot_z_90)),
           "valid Z 90-deg mount rotation should be accepted");

    Struct_BMI088_Calibration good_cal;
    good_cal.Gyro_Zero_Offset[0] = 0.005f;
    expect(imu.Set_Calibration(good_cal), "valid calibration should be accepted");

    imu.Start_For_Test(false);
    expect(!imu.Set_Mount_Rotation(Namespace_ALG_Matrix::Identity<3, 3>()),
           "Set_Mount_Rotation after Init must be rejected");
    expect(!imu.Set_Calibration(Struct_BMI088_Calibration()),
           "Set_Calibration after Init must be rejected");
    expect(near_f(imu.Get_Mount_Rotation()[1][0], 1.0f, 1.0e-6f),
           "rejected Set_Mount_Rotation overwrote previous matrix");
    expect(near_f(imu.Get_Fixed_Gyro_Offset()[0][0], 0.005f, 1.0e-6f),
           "rejected Set_Calibration overwrote previous calibration");
}

static Class_Matrix_f32<3, 1> inverted_tilted_accel()
{
    const float tilt = 2.0f * PI / 180.0f;
    const float diagonal = sinf(tilt) * cosf(0.25f * PI) * GRAVITY_ACCELERATION;
    return Vec3(diagonal, diagonal, -cosf(tilt) * GRAVITY_ACCELERATION);
}

static void test_raw_yaw_after_init()
{
    Test_BMI088 imu;
    imu.Start_For_Test(false);
    imu.Step(1000, Vec3(0.0f, 0.0f, 0.0f), inverted_tilted_accel(), true);
    const float yaw = imu.Get_Euler_Angle()[0][0];
    expect(near_f(yaw, -0.5f * PI, 1.0e-2f), "tilted inverted startup heading must be near -90 degrees");
    expect(near_f(yaw, imu.Raw_VQF_Yaw(), 1.0e-6f), "initial heading differs from raw VQF");
    expect(near_f(imu.Get_Accel_Body().Get_Modulus(), 0.0f, 1.0e-3f), "stationary gravity must cancel");
    std::printf("initial yaw %.6f deg\n", yaw * 180.0f / PI);

    Test_BMI088 gimbal;
    gimbal.Start_For_Test(false);
    gimbal.Step(1000, Vec3(0.0f, 0.0f, 0.0f), Vec3(-GRAVITY_ACCELERATION, 0.0f, 0.0f), true);
    expect(gimbal.Get_Quaternion().Is_Finite() && gimbal.Get_Euler_Angle().Is_Finite(),
           "gimbal-lock startup produced non-finite attitude");
}

static void test_raw_yaw_after_timeout_reset()
{
    Test_BMI088 imu;
    imu.Start_For_Test(false);
    const Class_Matrix_f32<3, 1> accel = inverted_tilted_accel();
    const Class_Matrix_f32<3, 1> still = Vec3(0.0f, 0.0f, 0.0f);
    uint64_t t_us = 1000;
    imu.Step(t_us, still, accel, true);
    const float initial_yaw = imu.Get_Euler_Angle()[0][0];
    for (uint32_t i = 0; i < 100; i++)
    {
        t_us += 500;
        imu.Step(t_us, Vec3(0.0f, 0.0f, -0.5f), accel, false);
    }
    const float moving_yaw = imu.Get_Euler_Angle()[0][0];
    expect(near_f(moving_yaw - initial_yaw, 0.025f, 1.0e-3f), "expected gyro integration before reset");
    expect(imu.Get_VQF_Reset_Counter() == 0, "unexpected reset before the gap");

    imu.Step(t_us + 200000, still, accel, true);
    const float reset_yaw = imu.Get_Euler_Angle()[0][0];
    expect(imu.Get_VQF_Reset_Counter() == 1, "200 ms gap must trigger one VQF reset");
    expect(near_f(reset_yaw, -0.5f * PI, 1.0e-2f), "tilted inverted reset heading must be near -90 degrees");
    expect(near_f(reset_yaw, initial_yaw, 1.0e-6f), "VQF reset must discard the integrated rotation");
    expect(near_f(reset_yaw, imu.Raw_VQF_Yaw(), 1.0e-6f), "heading after timeout differs from raw VQF");
    std::printf("yaw before gap %.6f deg, after reset %.6f deg\n", moving_yaw * 180.0f / PI, reset_yaw * 180.0f / PI);
}

int main(int argc, char **argv)
{
    expect(argc == 2, "expected test scenario name");
    if (std::strcmp(argv[1], "default_identity") == 0)
    {
        test_default_identity();
    }
    else if (std::strcmp(argv[1], "calibration_independent_of_heater") == 0)
    {
        test_calibration_independent_of_heater();
    }
    else if (std::strcmp(argv[1], "mount_rotation_upside_down") == 0)
    {
        test_mount_rotation_upside_down();
    }
    else if (std::strcmp(argv[1], "mount_rotation_tilted_dynamic") == 0)
    {
        test_mount_rotation_tilted_dynamic();
    }
    else if (std::strcmp(argv[1], "api_validation") == 0)
    {
        test_api_validation();
    }
    else if (std::strcmp(argv[1], "raw_yaw_after_init") == 0)
    {
        test_raw_yaw_after_init();
    }
    else if (std::strcmp(argv[1], "raw_yaw_after_timeout_reset") == 0)
    {
        test_raw_yaw_after_timeout_reset();
    }
    else
    {
        std::fprintf(stderr, "unknown scenario: %s\n", argv[1]);
        return 1;
    }
    return 0;
}
