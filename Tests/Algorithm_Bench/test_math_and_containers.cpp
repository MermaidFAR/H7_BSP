#include "bench_common.h"
#include "alg_basic.h"
#include "alg_complex.h"
#include "alg_fsm.h"
#include "alg_matrix.h"
#include "alg_pulse.h"
#include "alg_quaternion.h"
#include "alg_queue.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace {
using Q = Class_Quaternion_f32;
using V3 = Class_Matrix_f32<3, 1>;
using M3 = Class_Matrix_f32<3, 3>;
using DQuat = std::array<double, 4>;
namespace matrix = Namespace_ALG_Matrix;
namespace quat = Namespace_ALG_Quaternion;
constexpr double pi = 3.14159265358979323846;

void peak(double &maximum, double value)
{
    if (!std::isfinite(value))
        throw std::runtime_error("non-finite error in numerical comparison");
    maximum = std::max(maximum, std::abs(value));
}

DQuat components(const Q &q)
{
    return {q.Data[0], q.Data[1], q.Data[2], q.Data[3]};
}

double norm(const DQuat &q)
{
    return std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
}

// Chord lengths on S^3 retain resolution near zero; q and -q denote the same rotation.
double angle_error(const Q &actual, const DQuat &target)
{
    DQuat a = components(actual);
    double a_norm = norm(a), t_norm = norm(target);
    DQuat sum, diff;
    for (int i = 0; i < 4; ++i) {
        sum[i] = a[i] / a_norm + target[i] / t_norm;
        diff[i] = a[i] / a_norm - target[i] / t_norm;
    }
    double d = norm(diff), u = norm(sum);
    return 4 * std::atan2(std::min(d, u), std::max(d, u));
}

Q euler_via_matrix(const V3 &angles)
{
    return quat::From_Rotation_Matrix(matrix::From_Euler_Angle(
        angles.Data[0], angles.Data[1], angles.Data[2]));
}

void test_matrix(bench::Suite &s)
{
    s.run("Matrix", "rectangular_product_and_transpose", [&] {
        const float a[] = {2, -1, 3, 0.5f, 4, -2};
        const float b[] = {-1, 4, 2, 0, 3, 1};
        const Class_Matrix_f32<2, 3> left(a);
        const Class_Matrix_f32<3, 2> right(b);
        const auto product = left * right;
        const auto transposed = left.Get_Transpose();
        const double expected[] = {5, 11, 1.5, 0};
        double worst = 0;
        for (int i = 0; i < 4; ++i) peak(worst, product.Data[i] - expected[i]);
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 3; ++j)
                peak(worst, transposed[j][i] - a[i * 3 + j]);
        s.metric("rectangular_max_abs_error", worst, "absolute");
        s.check(worst == 0, "products of the binary-exact inputs and transpose");
    });
    s.run("Matrix", "pivoted_inverse_residual", [&] {
        double worst = 0;
        for (int sample = 0; sample < 64; ++sample) {
            // A zero leading diagonal forces an exchange. Scalar powers of two
            // exercise scale invariance while preserving the input condition number.
            const float t = sample / 64.0f;
            const float values[] = {0, 2+t, 1, 3, -1, 0.125f+t, 1, 1, 4};
            const M3 a = M3(values) * std::ldexp(1.0f, (sample % 41) - 20);
            bool valid = false;
            const M3 inverse = a.Get_Inverse(&valid);
            s.check(valid && inverse.Is_Finite(), "invertible matrix accepted");
            for (int i = 0; i < 3; ++i) {
                double row_sum = 0;
                for (int j = 0; j < 3; ++j) {
                    double entry = 0;
                    for (int k = 0; k < 3; ++k) entry += (double)a[i][k] * inverse[k][j];
                    row_sum += std::abs(entry - (i == j ? 1.0 : 0.0));
                }
                peak(worst, row_sum);
            }
        }
        s.metric("inverse_max_residual_inf_norm", worst, "absolute");
        s.check(worst < 1e-5, "maximum absolute row sum of A times inverse minus identity");
    });
    s.run("Matrix", "singular_and_nonfinite_inverse", [&] {
        const float cases[][4] = {{1, 2, 2, 4}, {0, 0, 1, 4}, {1, NAN, 0, 1},
                                  {1, 0, INFINITY, 1}};
        for (const auto &data : cases) {
            bool valid = true;
            const auto inverse = Class_Matrix_f32<2, 2>(data).Get_Inverse(&valid);
            s.check(!valid, "explicit failure flag");
            for (float x : inverse.Data) s.check(x == 0, "finite zero placeholder");
        }
    });
    s.run("Matrix", "nan_matrix_equality", [&] {
        const float bad[] = {NAN}, good[] = {1};
        bool equal = Class_Matrix_f32<1, 1>(bad) == Class_Matrix_f32<1, 1>(good);
        s.expect(!equal, "MATRIX_NAN_EQUALS_FINITE",
                 "User_File/Middleware/Algorithm/Matrix/alg_matrix.h:269",
                 "Compare 1x1 matrices [NaN] and [1] with operator==.",
                 "The matrices compare unequal.", "The matrices compare equal.");
    });
    const float base[] = {0, 2, 1, 3, -1, 0.125f, 1, 1, 4};
    M3 a(base);
    s.timing("Matrix", "inverse_3x3", 40000, [&](int i) {
        a[0][2] = 1.0f + (i % 17) / 32.0f;
        return a.Get_Inverse().Data[i % 9];
    });
}

void test_quaternion(bench::Suite &s)
{
    s.run("Quaternion", "normalized_composition_10000", [&] {
        const float axis_data[] = {0, 0.6f, 0.8f};
        const float step_angle = 0.002f;
        const Q step = quat::From_Axis_Angle(V3(axis_data), step_angle);
        Q state;
        double norm_drift = 0, worst = 0;
        for (int i = 1; i <= 10000; ++i) {
            state = (state * step).Get_Normalization();
            const double half = 0.5 * (double)step_angle * i;
            const DQuat truth = {std::cos(half), 0, 0.6 * std::sin(half), 0.8 * std::sin(half)};
            peak(norm_drift, norm(components(state)) - 1);
            peak(worst, angle_error(state, truth));
        }
        s.metric("composition_max_unit_norm_error", norm_drift, "absolute");
        s.metric("composition_max_geodesic_error", worst * 180 / pi, "deg");
        s.check(norm_drift < 2e-7 && worst < 2e-4, "normalized rotations track analytic angles");
    });
    s.run("Quaternion", "regular_round_trips", [&] {
        double worst = 0;
        const float yaw_pitch_roll[] = {-0.7f, 0.4f, 1.1f};
        const V3 angles(yaw_pitch_roll);
        peak(worst, angle_error(quat::From_Euler_Angle(angles), components(euler_via_matrix(angles))));
        const float axis_data[] = {0.6f, 0, -0.8f};
        for (float theta : {0.25f, 1.4f, 2.6f}) {
            const Q initial = quat::From_Axis_Angle(V3(axis_data), theta);
            const double half = theta * 0.5;
            const DQuat truth = {std::cos(half), 0.6 * std::sin(half), 0, -0.8 * std::sin(half)};
            peak(worst, angle_error(initial, truth));
            peak(worst, angle_error(quat::From_Rotation_Matrix(initial.Get_Rotation_Matrix()), truth));
            peak(worst, angle_error(euler_via_matrix(initial.Get_Euler_Angle()), truth));
            peak(worst, angle_error(quat::From_Euler_Angle(initial.Get_Euler_Angle()), truth));
            const auto aa = initial.Get_Axis_Angle();
            peak(worst, angle_error(quat::From_Axis_Angle(V3(aa.Data), aa.Data[3]), truth));
        }
        for (const auto &axis : {matrix::Axis_X_3d(), matrix::Axis_Y_3d(), matrix::Axis_Z_3d()}) {
            const Q q = quat::From_Axis_Angle(axis, (float)pi);
            peak(worst, angle_error(quat::From_Rotation_Matrix(q.Get_Rotation_Matrix()), components(q)));
        }
        s.metric("regular_roundtrip_max_error", worst * 180 / pi, "deg");
        s.check(worst < 5e-6, "rotation equivalence through all nonsingular conversions");
    });
    s.run("Quaternion", "axis_angle_negative_x", [&] {
        const Q q = quat::From_Axis_Angle(-matrix::Axis_X_3d(), (float)(pi / 2));
        double error = 0;
        for (const Q &rotation : {q, q * -1.0f}) {
            const auto aa = rotation.Get_Axis_Angle();
            s.check(aa.Data[0] >= 0 && std::abs(aa.Data[3]) <= pi,
                    "canonical axis and signed principal angle for both quaternion signs");
            peak(error, angle_error(quat::From_Axis_Angle(V3(aa.Data), aa.Data[3]), components(q)));
        }
        s.metric("negative_axis_roundtrip_error", error * 180 / pi, "deg");
        s.expect(error < 5e-6, "QUAT_AXIS_ANGLE_SIGN",
                 "User_File/Middleware/Algorithm/Quaternion/alg_quaternion.h:475",
                 "Convert a +90 degree rotation about (-1,0,0) to axis-angle and back.",
                 "Both representations describe the same rotation.",
                 "Axis-angle round-trip error (deg) = " + std::to_string(error * 180 / pi));
    });
    s.run("Quaternion", "gimbal_lock_pitch_finite", [&] {
        for (int sign : {-1, 1}) {
            const Q q(0.5f, 0.5f, sign * 0.5f, -sign * 0.5f);
            const auto e = q.Get_Euler_Angle();
            s.check(e.Is_Finite() && std::abs(e.Data[1] - sign * pi / 2) < 1e-6,
                    "yaw, pitch and roll stay finite at exact gimbal lock");
        }
    });
    s.run("Quaternion", "gimbal_lock_rotation_roundtrip", [&] {
        double error = 0;
        for (int sign : {-1, 1}) {
            const Q q(0.5f, 0.5f, sign * 0.5f, -sign * 0.5f);
            const auto angles = q.Get_Euler_Angle();
            s.check(angles.Data[2] == 0, "canonical zero roll at either pitch pole");
            peak(error, angle_error(euler_via_matrix(angles), components(q)));
            peak(error, angle_error(quat::From_Euler_Angle(angles), components(q)));
        }
        s.metric("gimbal_lock_roundtrip_error", error * 180 / pi, "deg");
        s.expect(error < 5e-6, "QUAT_GIMBAL_ROTATION_LOSS",
                 "User_File/Middleware/Algorithm/Quaternion/alg_quaternion.h:355",
                 "Get_Euler_Angle() of (w,x,y,z)=(0.5,0.5,0.5,-0.5), rebuild ZYX rotation.",
                 "Euler angles can be nonunique, but must represent the input orientation.",
                 "Gimbal-lock round-trip error (deg) = " + std::to_string(error * 180 / pi));
    });
    s.run("Quaternion", "imaginary_basis_x", [&] {
        const Q x = quat::Unit_Imaginary_X();
        s.expect(x.Data[0] == 0 && x.Data[1] == 1 && x.Data[2] == 0 && x.Data[3] == 0,
                 "QUAT_UNIT_I_IS_REAL", "User_File/Middleware/Algorithm/Quaternion/alg_quaternion.cpp:56",
                 "Call Unit_Imaginary_X().", "Expected (w,x,y,z)=(0,1,0,0).",
                 "Returned (w,x,y,z)=(1,0,0,0).");
    });
    const Q step = quat::From_Axis_Angle(matrix::Axis_Y_3d(), 0.003f);
    Q state;
    s.timing("Quaternion", "multiply_and_normalize", 250000, [&](int) {
        state = (state * step).Get_Normalization();
        return state.Data[0];
    });
}

void test_complex_basic(bench::Suite &s)
{
    s.run("Complex", "arithmetic_and_polar", [&] {
        double worst = 0;
        for (int i = -25; i <= 25; ++i) {
            const Class_Complex_f32 a(i / 8.0f, -2.25f), b(0.5f, i / 16.0f);
            const std::complex<double> x(a.Get_Real(), a.Get_Imaginary()), y(b.Get_Real(), b.Get_Imaginary());
            const auto compare = [&](const Class_Complex_f32 &z, std::complex<double> truth) {
                peak(worst, std::abs(std::complex<double>(z.Get_Real(), z.Get_Imaginary()) - truth));
            };
            compare(a * b, x * y);
            compare(a / b, x / y);
            compare(a.Get_Inverse(), 1.0 / x);
            compare(a.Get_Conjugate(), std::conj(x));
            compare(Namespace_ALG_Complex::Polar(2, i / 8.0f), std::polar(2.0, i / 8.0));
        }
        s.metric("complex_max_abs_error", worst, "absolute");
        s.check(worst < 2e-6, "agreement with standard double complex arithmetic");
    });
    s.run("Complex", "division_across_scales", [&] {
        using Z = Class_Complex_f32;
        const Z one(1.0f, 0.0f);
        const Z zero(0.0f, -0.0f);
        const auto invalid = [](const Z &z) {
            return std::isnan(z.Get_Real()) && std::isnan(z.Get_Imaginary());
        };
        s.check(std::abs((one / Z(0.0005f)).Get_Real() - 2000.0f) < 0.001f,
                "a nonzero divisor below the old squared-norm cutoff is valid");
        Z assigned = one;
        assigned /= zero;
        s.check(invalid(one / zero) && invalid(assigned) && invalid(zero.Get_Inverse()) && invalid(zero / zero),
                "zero division and inverse must be visible to the caller");
        s.check(invalid(Z(1e30f) / Z(1e-30f)) && invalid(one / Z(NAN, 1.0f)),
                "reject unrepresentable and nonfinite quotients");
        const auto identity = zero.Get_Rotation_Matrix();
        s.check(identity[0][0] == 1 && identity[0][1] == 0 && identity[1][0] == 0 && identity[1][1] == 1,
                "zero keeps the identity rotation fallback");

        double worst = 0;
        for (float scale : {1e-30f, 0.0005f, 1.0f, 1e30f}) {
            const Z a(0.25f, -0.75f), b(-scale, 2.0f * scale);
            const std::complex<double> x(a.Get_Real(), a.Get_Imaginary()), y(b.Get_Real(), b.Get_Imaginary());
            const auto compare = [&](const Z &z, std::complex<double> truth) {
                const std::complex<double> result(z.Get_Real(), z.Get_Imaginary());
                peak(worst, std::abs(result - truth) / std::abs(truth));
            };
            compare(a / b, x / y);
            compare(b.Get_Inverse(), 1.0 / y);
            assigned = a;
            assigned /= b;
            compare(assigned, x / y);
            assigned = b;
            assigned /= assigned;
            compare(assigned, 1.0);
            const Z imaginary(0.0f, scale);
            compare(one / imaginary, {0.0, -1.0 / scale});
            const auto rotation = imaginary.Get_Rotation_Matrix();
            s.check(rotation[0][0] == 0 && rotation[0][1] == -1 && rotation[1][0] == 1 && rotation[1][1] == 0,
                    "a positive imaginary value rotates by a quarter turn at any scale");
        }
        s.metric("complex_division_max_relative_error", worst, "relative");
        s.check(worst <= 2 * std::numeric_limits<float>::epsilon(), "complex quotients agree with double reference");
    });
    const Class_Complex_f32 divisor(0.7f, -0.4f);
    s.timing("Complex", "complex_division", 200000, [&](int i) {
        const Class_Complex_f32 z(2, i % 37);
        const auto out = z / divisor;
        return out.Get_Imaginary() + out.Get_Real();
    });
    s.run("Basic", "mapping_and_nonfinite", [&] {
        s.check(Basic_Math_Float_To_Int(-5, -1, 1, 10, 30) == 10, "low limit");
        s.check(Basic_Math_Float_To_Int(-0.5f, 1, -1, 10, 30) == 25, "descending input");
        s.check(Basic_Math_Float_To_Int(1, -1, 1, INT32_MIN, INT32_MAX) == INT32_MAX, "int32 endpoint");
        s.check(Basic_Math_Int_To_Float(2, 0, 1, 1, 4) == 7, "extrapolating integer mapping");
        s.check(Basic_Math_Float_To_Int(NAN, 0, 1, 1, 2) == 0, "invalid source sample");
        s.check(Basic_Math_Int_To_Float(2, 1, 1, 0, 1) == 0, "degenerate mapping domain");
        s.check(Basic_Math_Is_Invalid_Float(INFINITY) && Basic_Math_Is_Invalid_Float(NAN)
                && !Basic_Math_Is_Invalid_Float(std::numeric_limits<float>::denorm_min())
                && !Basic_Math_Is_Invalid_Float(-0.0f), "library float validity policy");
        uint32_t raw32 = 0x80010203U;
        Basic_Math_Endian_Reverse_32(&raw32);
        s.check(raw32 == 0x03020180U, "in-place 32-bit endian reverse handles high-bit MSB");
        uint32_t overlap32 = 0x80010203U;
        s.check(Basic_Math_Endian_Reverse_32(&overlap32, &overlap32) == 0x03020180U && overlap32 == 0x03020180U,
                "overlapping 32-bit endian reverse swaps bytes safely");
    });
    s.run("Basic", "sinc_and_angle_wrap", [&] {
        double worst = 0;
        for (int i = -160; i <= 160; ++i) {
            const double x = i / 8.0;
            peak(worst, Basic_Math_Sinc((float)x) - (i == 0 ? 1 : std::sin(x) / x));
            const double wrapped = x - 8.0 * std::floor((x + 4.0) / 8.0);
            s.check(Basic_Math_Modulus_Normalization((float)x, 8) == wrapped,
                    "half-open wrap interval");
        }
        s.metric("sinc_max_abs_error", worst, "absolute");
        s.check(worst < 1e-7, "sinc agrees with double and its removable limit");
    });
    s.timing("Basic", "sinc", 200000, [](int i) { return Basic_Math_Sinc((i % 513) * 0.125f); });
}

unsigned pulse_a, pulse_b;
void count_a() { ++pulse_a; }
void count_b() { ++pulse_b; }

void test_containers(bench::Suite &s)
{
    s.run("FSM", "transition_and_residence", [&] {
        Class_FSM<3> fsm;
        fsm.Init(2);
        double worst_count_error = 0;
        const unsigned sequence[] = {2, 1, 0, 2, 2};
        for (unsigned next : sequence) {
            fsm.Set_Status(next);
            s.check(fsm.Get_Now_Status_Serial() == next, "state select");
            for (unsigned idx = 0; idx < 3; ++idx) {
                s.check((fsm.Status[idx].Status_Stage == Status_Stage_ENABLE) == (idx == next)
                        && fsm.Status[idx].Count_Time == 0, "exclusive active state and counter reset");
            }
            for (unsigned tick = 1; tick <= 5; ++tick) {
                fsm.TIM_Calculate_PeriodElapsedCallback();
                peak(worst_count_error, (double)fsm.Status[next].Count_Time - tick);
            }
        }
        s.metric("residence_max_counter_error", worst_count_error, "ticks");
        s.check(worst_count_error == 0, "residence time advances");
    });
    Class_FSM<3> fsm;
    fsm.Init();
    s.timing("FSM", "transition_and_tick", 200000, [&](int i) {
        fsm.Set_Status(i % 3);
        fsm.TIM_Calculate_PeriodElapsedCallback();
        return fsm.Status[(i + 1) % 3].Count_Time + fsm.Get_Now_Status_Serial();
    });
    s.run("Queue", "full_fifo_wraparound_and_clear", [&] {
        Class_Queue<int, 3> q;
        q.Init();
        s.check(q.Get_Length() == 0, "empty initial state");
        for (int i = 0; i < 3; ++i) q.Push(i);
        double worst_payload_error = 0;
        for (int i = 0; i < 30; ++i) {
            q.Push(999);
            s.check(q.Get_Length() == 3 && q.Get_Front() == i && q.Get_Rear() == i + 2,
                    "overflow preserves prior queue and both endpoints");
            peak(worst_payload_error, (double)q.Pop() - i);
            q.Push(i + 3);
        }
        s.metric("fifo_max_payload_error", worst_payload_error, "integer");
        s.check(worst_payload_error == 0, "oldest entry removed");
        s.check(q.Pop() == 30 && q.Pop() == 31 && q.Pop() == 32 && q.Get_Length() == 0,
                "drain after repeated wraparound");
        q.Push(7);
        q.Clear();
        q.Push(8);
        s.check(q.Get_Length() == 1 && q.Pop() == 8 && q.Get_Length() == 0, "clear and reuse");
    });
    s.run("Queue", "empty_pop_stale_value", [&] {
        // An optional payload makes both initial storage and an empty result distinguishable.
        Class_Queue<std::optional<int>, 1> q;
        q.Init();
        q.Push(7);
        s.check(q.Pop() == 7 && q.Get_Length() == 0, "single item consumed");
        const auto empty = q.Pop();
        s.expect(!empty.has_value(), "QUEUE_EMPTY_POP_REPEATS_PAYLOAD",
                 "User_File/Middleware/Algorithm/Queue/alg_queue.h:170",
                 "Capacity 1 with optional<int> payload: Init(); Push(7); Pop(); Pop().",
                 "An empty pop must not deliver an already consumed payload.",
                 "Second Pop() yields 7 with Get_Length()==0. Callers must check length before Pop().");
    });
    Class_Queue<int, 3> queue;
    queue.Init();
    queue.Push(3);
    queue.Push(4);
    s.timing("Queue", "fifo_push_pop", 200000, [&](int i) {
        queue.Push(i);
        return queue.Pop();
    });
    const PulseEntry_t entries[] = {{3, count_a}, {5, count_b}};
    s.run("Pulse", "periodic_dispatch_boundaries", [&] {
        pulse_a = pulse_b = 0;
        Pulse_Dispatch(nullptr, 0, 0);
        double worst_dispatch_error = 0;
        for (uint32_t tick = 0; tick <= 30; ++tick) {
            Pulse_Dispatch(entries, 2, tick);
            peak(worst_dispatch_error, (double)pulse_a - (1 + tick / 3));
            peak(worst_dispatch_error, (double)pulse_b - (1 + tick / 5));
        }
        s.metric("dispatch_max_event_count_error", worst_dispatch_error, "callbacks");
        s.check(worst_dispatch_error == 0, "all due callbacks fire at the expected ticks");
        // Each call dispatches the supplied tick; repetition does not implement edge debouncing.
        Pulse_Dispatch(entries, 2, 30);
        s.check(pulse_a == 12 && pulse_b == 8, "repeat call on a due tick");
        Pulse_Dispatch(entries, 2, UINT32_MAX);
        s.check(pulse_a == 13 && pulse_b == 9, "largest uint32 tick");
        const PulseEntry_t custom[] = {{0, count_a}, {1, nullptr}, {5, count_b}, {0, nullptr}};
        Pulse_Dispatch(nullptr, 1, 0);
        Pulse_Dispatch(custom, 4, 0);
        Pulse_Dispatch(custom, 4, 1);
        Pulse_Dispatch(custom, 4, 5);
        s.check(pulse_a == 13 && pulse_b == 11, "disabled rows do not affect active callbacks");
    });
    s.timing("Pulse", "dispatch_two_periods", 200000, [&](int i) {
        Pulse_Dispatch(entries, 2, (uint32_t)i);
        return pulse_a + pulse_b;
    });
}
} // namespace

int main(int argc, char **argv)
{
    bench::Suite suite("test_math_and_containers");
    test_matrix(suite);
    test_quaternion(suite);
    test_complex_basic(suite);
    test_containers(suite);
    return suite.finish(argc, argv);
}
