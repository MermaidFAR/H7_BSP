/**
 * @file test_policy_and_sysid.cpp
 * @author zzm
 * @brief 策略推理和辨识激励的独立数值回归
 */

/* Includes ------------------------------------------------------------------*/

#include "bench_common.h"
#include "alg_cbf.h"
#include "alg_policy.h"
#include "alg_sysid_excitation.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

static bench::Suite Suite("test_policy_and_sysid");

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

static void Fill(float *data, int length, int seed)
{
    for (int i = 0; i < length; i++)
    {
        data[i] = (float) (0.25 * sin(0.91 * i + seed) + 0.17 * cos(0.37 * i - seed));
    }
}

static double Activation(double x, int mode)
{
    switch (mode)
    {
    case POLICY_ACT_RELU:
        return fmax(0.0, x);
    case POLICY_ACT_ELU:
        return x < 0.0 ? 1.25 * (exp(x) - 1.0) : x;
    case POLICY_ACT_TANH:
        return tanh(x);
    case POLICY_ACT_SWISH:
        return x / (1.0 + exp(-x));
    default:
        return x;
    }
}

static void Test_MLP()
{
    float w1[32 * 8], w2[16 * 32], w3[4 * 16], b1[32], b3[4];
    Fill(w1, 256, 1);
    Fill(w2, 512, 2);
    Fill(w3, 64, 3);
    Fill(b1, 32, 4);
    Fill(b3, 4, 5);
    float obs[8], mean[8], inv[8], action[4], scratch[64];
    Fill(mean, 8, 6);
    const float scale[] = {2.0f, -3.0f, 0.75f, -0.5f};
    const float offset[] = {0.25f, -0.5f, 0.0f, 0.125f};
    const float lower[] = {-0.125f, -0.25f, -100.0f, -100.0f};
    const float upper[] = {0.125f, 0.25f, 100.0f, 100.0f};
    Struct_Policy_Layer_Desc layers[] = {
        {w1, b1, 8, 32, POLICY_ACT_LINEAR, 1.25f},
        {w2, nullptr, 32, 16, POLICY_ACT_LINEAR, 1.25f},
        {w3, b3, 16, 4, POLICY_ACT_LINEAR, 1.25f}};
    Class_Policy_MLP model;
    double error = 0.0;
    for (int i = 0; i < 8; i++)
    {
        inv[i] = 0.5f * (float) (i + 1);
    }
    Struct_Policy_MLP_Config config = {layers, 3, {mean, inv, 0.75f}, {scale, offset, lower, upper}};
    for (int mode = POLICY_ACT_LINEAR; mode <= POLICY_ACT_SWISH; mode++)
    {
        for (int k = 0; k < 3; k++)
        {
            layers[k].Activation = (Enum_Policy_Activation) mode;
        }
        Suite.check(model.Init(config, scratch, scratch + 32, 32), "8-32-16-4");
        Suite.check(model.Get_Input_Dim() == 8 && model.Get_Output_Dim() == 4 &&
                    model.Get_Layer_Count() == 3 && model.Is_Initialized(), "dimensions");
        for (int step = 0; step < 24; step++)
        {
            double ref[4][32];
            for (int i = 0; i < 8; i++)
            {
                obs[i] = (float) sin(0.23 * step + i);
                double x = ((double) obs[i] - (double) mean[i]) * (double) inv[i];
                ref[0][i] = fmin(0.75, fmax(-0.75, x));
            }
            for (int k = 0; k < 3; k++)
            {
                const Struct_Policy_Layer_Desc &layer = layers[k];
                for (int j = 0; j < layer.Out_Dim; j++)
                {
                    double y = layer.Biases ? (double) layer.Biases[j] : 0.0;
                    for (int i = 0; i < layer.In_Dim; i++)
                    {
                        y += ref[k][i] * (double) layer.Weights[j * layer.In_Dim + i];
                    }
                    ref[k + 1][j] = Activation(y, mode);
                }
            }
            Suite.check(model.Infer(obs, 8, action, 4), "MLP inference");
            for (int j = 0; j < 4; j++)
            {
                double y = ref[3][j] * (double) scale[j] + (double) offset[j];
                y = fmin((double) upper[j], fmax((double) lower[j], y));
                double diff = fabs((double) action[j] - y);
                Suite.check(diff < 1e-5, "activation and affine maps");
                error = fmax(error, diff);
            }
        }
    }
    Suite.metric("mlp_max_abs_error", error, "action");
}

static void Test_Invalid()
{
    Class_Policy_MLP model;
    float buffer[4], out[2] = {1.0f, 1.0f};
    const float x[] = {1.0f, 2.0f}, bad[] = {1.0f, NAN, 0.0f, 0.0f}, huge[] = {INFINITY, 1.0f};
    const float weights[] = {1.0f, 2.0f, 3.0f, 4.0f};
    const Struct_Policy_Layer_Desc layer = {weights, nullptr, 2, 2};
    Struct_Policy_MLP_Config config = {&layer, 1, {}, {}};
    Suite.check(!model.Infer(x, 2, out, 2) && out[0] == 0 && out[1] == 0, "uninitialized");
    Suite.check(model.Init(config, buffer, buffer + 2, 2), "valid");
    Suite.check(!model.Init(config, buffer + 1, buffer, 2), "partial overlap");
    Suite.check(!model.Init(config, buffer, buffer, 2), "full overlap");
    Suite.check(!model.Init(config, buffer, buffer + 2, 1), "small scratch");
    Suite.check(!model.Init(config, nullptr, buffer, 2), "null scratch");
    Struct_Policy_Layer_Desc invalid[] = {layer, {weights, nullptr, 1, 2}};
    config.Layers = invalid;
    config.Layer_Count = 2;
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "disconnected layers");
    config.Layer_Count = 0;
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "empty network");
    config.Layer_Count = 1;
    invalid[0].Weights = nullptr;
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "null weights");
    invalid[0].Weights = bad;
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "NaN weights");
    invalid[0] = layer;
    invalid[0].Biases = huge;
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "Inf bias");
    invalid[0] = {weights, nullptr, 2, 2, POLICY_ACT_ELU, 0.0f};
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "ELU alpha");
    invalid[0].Activation = (Enum_Policy_Activation) 255;
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "unknown activation");
    invalid[0] = layer;
    config.Obs_Norm = {bad, x, 0.0f};
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "NaN mean");
    config.Obs_Norm = {nullptr, x, 0.0f};
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "partial norm");
    config.Obs_Norm = {};
    config.Action_Map.Scale = huge;
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "Inf scale");
    config.Action_Map = {nullptr, nullptr, weights + 2, x};
    Suite.check(!model.Init(config, buffer, buffer + 2, 2), "inverted limits");
    Suite.check(model.Infer(x, 2, out, 2) && out[0] == 5 && out[1] == 11, "preserved");
    Suite.check(!model.Infer(bad, 2, out, 2) && out[0] == 0 && out[1] == 0, "NaN input");
    Suite.check(!model.Infer(huge, 2, out, 2) && out[0] == 0 && out[1] == 0, "Inf input");
    Suite.check(!model.Infer(nullptr, 2, out, 2) && !model.Infer(x, 2, nullptr, 2), "null data");
    Suite.check(!model.Infer(x, 1, out, 2) && !model.Infer(x, 2, out, 1), "wrong size");
    const float overflow[] = {FLT_MAX, 0.0f};
    Suite.check(!model.Infer(overflow, 2, out, 2) && out[0] == 0 && out[1] == 0, "partial result cleared");
}

static void Test_GRU()
{
    const int I = 3, H = 5;
    float wi[3 * H * I], wh[3 * H * H], bi[3 * H], bh[3 * H];
    Fill(wi, 3 * H * I, 11);
    Fill(wh, 3 * H * H, 12);
    Fill(bi, 3 * H, 13);
    Fill(bh, 3 * H, 14);
    Struct_Policy_GRU_Config config = {wi, wh, bi, bh, I, H};
    float hidden[H], scratch[3 * H], input[I], out[H];
    Class_Policy_GRU cell;
    Suite.check(!cell.Reset() && !cell.Step(input, I), "not initialized");
    Suite.check(!cell.Init(config, hidden, scratch, 3 * H - 1), "scratch size");
    Suite.check(!cell.Init(config, scratch + 1, scratch, 3 * H), "state overlap");
    Suite.check(cell.Init(config, hidden, scratch, 3 * H), "init");
    Suite.check(cell.Is_Initialized() && cell.Get_Input_Dim() == I && cell.Get_Hidden_Dim() == H &&
                cell.Get_Hidden_State() == hidden, "GRU getters");
    Suite.check(cell.Reset(bh), "custom initial state");
    double state[H], error = 0.0;
    for (int i = 0; i < H; i++)
    {
        state[i] = (double) bh[i];
    }
    for (int step = 0; step < 50; step++)
    {
        Fill(input, I, step);
        double x[3 * H], h[3 * H];
        for (int j = 0; j < 3 * H; j++)
        {
            x[j] = (double) bi[j];
            h[j] = (double) bh[j];
            for (int i = 0; i < I; i++)
            {
                x[j] += (double) wi[j * I + i] * (double) input[i];
            }
            for (int i = 0; i < H; i++)
            {
                h[j] += (double) wh[j * H + i] * state[i];
            }
        }
        Suite.check(cell.Step(input, I, out), "GRU step");
        for (int i = 0; i < H; i++)
        {
            double r = 1.0 / (1.0 + exp(-x[i] - h[i]));
            double z = 1.0 / (1.0 + exp(-x[i + H] - h[i + H]));
            double n = tanh(x[i + 2 * H] + r * h[i + 2 * H]);
            state[i] = n + z * (state[i] - n);
            double diff = fabs(state[i] - (double) hidden[i]);
            Suite.check(diff < 1e-6 && out[i] == hidden[i], "GRUCell reference");
            error = fmax(error, diff);
        }
    }
    input[1] = NAN;
    float invalid[H] = {0.0f, INFINITY};
    Suite.check(!cell.Step(input, I) && !cell.Reset(invalid) &&
                !cell.Step(input, I - 1) && memcmp(out, hidden, sizeof(out)) == 0, "state unchanged");
    float invalid_bias[3 * H] = {};
    invalid_bias[3 * H - 1] = NAN;
    config.b_hh = invalid_bias;
    Suite.check(!cell.Init(config, hidden, scratch, 3 * H) &&
                memcmp(out, hidden, sizeof(out)) == 0, "invalid GRU configuration");
    Suite.check(cell.Reset(), "reset");
    for (int i = 0; i < H; i++)
    {
        Suite.check(hidden[i] == 0.0f, "cleared");
    }
    Suite.metric("gru_max_abs_error", error, "hidden");

    const float late_overflow[6] = {0, 0, 0, 0, 0, 2};
    const float zeros[12] = {};
    const float large = FLT_MAX;
    Suite.check(cell.Init({late_overflow, zeros, nullptr, nullptr, 1, 2}, hidden, scratch, 6) &&
                cell.Reset(bh) && !cell.Step(&large, 1) && hidden[0] == bh[0] && hidden[1] == bh[1],
                "last candidate overflow must not commit any state");
}

static void Test_Barrier()
{
    Class_Policy_MLP model;
    Class_CBF_Scalar cbf;
    float gain = 10.0f, a, b, x = 0.9f, u = 0.0f;
    const Struct_Policy_Layer_Desc layer = {&gain, nullptr, 1, 1};
    Suite.check(model.Init({&layer, 1, {}, {}}, &a, &b, 1) &&
                cbf.Init_First_Order(-1.0f, 1.0f, 2.0f, 1.0f, -20.0f, 20.0f), "composition");
    for (int i = 0; i < 200; i++)
    {
        Suite.check(model.Infer(&x, 1, &u, 1) && x + 0.02f * u > 1.0f, "unsafe nominal");
        Suite.check(cbf.Filter_First_Order(u, x) && cbf.Is_Active() &&
                    fabsf(cbf.Get_Out() - 2.0f * (1.0f - x)) < 1e-6f, "barrier projection");
        x += 0.02f * cbf.Get_Out();
        Suite.check(x <= 1.0f && x >= 0.9f, "safe state");
    }
}

static void Test_PRBS()
{
    Class_SysID_Excitation source;
    Suite.check(!source.Start() && source.Step() == 0 && source.Get_Mode() == SYSID_MODE_NONE, "idle");
    Suite.check(!source.Init_PRBS(NAN, 1, 1) && !source.Init_PRBS(1, 0, 1) &&
                !source.Init_PRBS(-1, 1, 1) && !source.Init_PRBS(1, 1, 0) &&
                !source.Init_PRBS(1, 1, INFINITY) && !source.Init_PRBS(1, 1, 1, 0) &&
                !source.Init_PRBS(1, 1, 1, 1, 0), "invalid PRBS");
    const float dt = 1.0f / 1024.0f;
    Suite.check(source.Init_PRBS(2, 3, 196605.0f * dt, dt) &&
                source.Get_Mode() == SYSID_MODE_PRBS && source.Start(), "start PRBS");
    uint16_t reg = 0xACE1U;
    int positive = 0;
    for (int i = 0; i < 65535; i++)
    {
        float expected = (reg & 1U) ? 2.0f : -2.0f;
        for (int k = 0; k < 3; k++)
        {
            Suite.check(source.Step() == expected && source.Is_Running(), "held bit");
        }
        positive += source.Get_Out() > 0.0f;
        reg = (reg & 1U) ? (reg >> 1) ^ 0xB400U : reg >> 1;
    }
    Suite.check(positive == 32768 && reg == 0xACE1U, "full period balance");
    Suite.check(source.Step() == 0 && source.Get_State() == SYSID_STATE_FINISHED &&
                source.Get_Progress() == 1.0f && source.Step() == 0, "expiry");
    Suite.check(source.Start() && source.Step() == 2.0f, "restart");
    source.Stop();
    Suite.check(source.Get_State() == SYSID_STATE_IDLE && source.Get_Out() == 0 &&
                !source.Is_Running() && source.Step() == 0, "immediate stop");
    Suite.check(source.Init_PRBS(1, 1, 0.0025f, 0.001f, 2) && source.Start() &&
                source.Step() == -1 && source.Step() == 1 && source.Step() == -1 &&
                source.Step() == 0, "fractional duration");
    Suite.metric("positive_bits", positive, "bits");
}

static void Test_Chirp()
{
    Class_SysID_Excitation source;
    const float dt = 1.0f / 1024.0f;
    Suite.check(!source.Init_Chirp(1, 1, 0.45f / dt, 1, false, dt) &&
                !source.Init_Chirp(1, 1, 512, 1) && !source.Init_Chirp(1, 3, 2, 1) &&
                !source.Init_Chirp(1, 0, 2, 1) && !source.Init_Chirp(0, 1, 2, 1) &&
                !source.Init_Chirp(1, 1, NAN, 1) && !source.Init_Chirp(1, 1, 2, INFINITY) &&
                !source.Init_Chirp(1, 1, 2, 1, true, 0), "frequency and duration guards");
    const double tau = 6.283185307179586;
    for (int mode = 0; mode < 2; mode++)
    {
        Suite.check(source.Init_Chirp(2, 8, 128, 2, mode != 0, dt) && source.Start(), "chirp");
        Suite.check(source.Get_Mode() == (mode ? SYSID_MODE_CHIRP_LOG : SYSID_MODE_CHIRP_LINEAR), "mode");
        double error = 0.0, previous = 0.0, last_crossing = 0.0;
        int crossings = 0;
        for (int i = 0; i < 2048; i++)
        {
            double t = i / 1024.0;
            double cycles = mode ? 16.0 * (pow(16.0, t / 2.0) - 1.0) / log(16.0) : 8.0 * t + 30.0 * t * t;
            double y = (double) source.Step();
            double diff = fabs(y - 2.0 * sin(tau * cycles));
            error = fmax(error, diff);
            Suite.check(diff < 1e-6 && fabs(y) <= 2.0 && source.Is_Running(), "integrated phase");
            Suite.check(source.Get_Elapsed_Time() == (float) t &&
                        source.Get_Progress() == (float) (t / 2.0), "sample timestamp");
            if (previous < 0.0 && y >= 0.0)
            {
                double crossing = t - y / (y - previous) / 1024.0;
                double hz = 1.0 / (crossing - last_crossing);
                Suite.check(hz >= 8.0 && hz <= 128.0, "local frequency");
                last_crossing = crossing;
                crossings++;
            }
            previous = y;
        }
        Suite.check(crossings > 80 && source.Step() == 0 && source.Get_Out() == 0 &&
                    source.Get_State() == SYSID_STATE_FINISHED && source.Get_Elapsed_Time() == 2.0f &&
                    source.Get_Progress() == 1 && source.Step() == 0, "chirp expiry");
        Suite.check(source.Start() && source.Step() == 0 && source.Step() > 0, "phase restart");
        source.Stop();
        Suite.check(source.Get_Out() == 0 && source.Step() == 0, "stop chirp");
        Suite.metric(mode ? "log_max_abs_error" : "linear_max_abs_error", error, "amplitude");
    }
    Suite.check(source.Init_Chirp(1, 2, 2, 0.002f, true) && source.Start() &&
                source.Step() == 0 && source.Step() > 0 && source.Step() == 0, "constant frequency");
}

struct Struct_Policy_Benchmark
{
    Class_Policy_MLP Model;
    float Input[8] = {};
    float Output[4] = {};

    double operator()(int i)
    {
        Input[0] = (float) i;
        return Model.Infer(Input, 8, Output, 4) ? (double) Output[0] : 0.0;
    }
};

static Class_SysID_Excitation Timing_Source;

static double Time_Chirp(int)
{
    return (double) Timing_Source.Step();
}

int main(int argc, char **argv)
{
    Suite.run("Policy", "MLP reference", Test_MLP);
    Suite.run("Policy", "fail closed", Test_Invalid);
    Suite.run("Policy", "GRUCell reference", Test_GRU);
    Suite.run("Policy", "CBF closed loop", Test_Barrier);
    Suite.run("SysID", "PRBS", Test_PRBS);
    Suite.run("SysID", "chirp", Test_Chirp);

    float weights[32], a[8], b[8];
    Fill(weights, 32, 1);
    const Struct_Policy_Layer_Desc layer = {weights, nullptr, 8, 4};
    Struct_Policy_Benchmark timing;
    timing.Model.Init({&layer, 1, {}, {}}, a, b, 8);
    Suite.timing("Policy", "MLP 8x4", 10000, timing);
    Timing_Source.Init_Chirp(1, 1, 100, 10, true);
    Timing_Source.Start();
    Suite.timing("SysID", "log chirp", 10000, Time_Chirp);
    return Suite.finish(argc, argv);
}
