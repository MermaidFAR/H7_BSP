/**
 * @file alg_policy.cpp
 * @author zzm
 * @brief 定长策略推理
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_policy.h"
#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

static bool Policy_Overlap(const float *a, uint16_t count_a, const float *b, uint16_t count_b)
{
    uintptr_t first = (uintptr_t) a;
    uintptr_t second = (uintptr_t) b;
    if (first <= second)
    {
        return (second - first < count_a * sizeof(float));
    }
    return (first - second < count_b * sizeof(float));
}

static bool Policy_Finite(const float *data, uint32_t count)
{
    if (data == nullptr || count > SIZE_MAX / sizeof(float))
    {
        return (false);
    }
    for (uint32_t i = 0; i < count; i++)
    {
        if (Basic_Math_Is_Invalid_Float(data[i]))
        {
            return (false);
        }
    }
    return (true);
}

static bool Policy_Optional_Finite(const float *data, uint32_t count)
{
    return (data == nullptr || Policy_Finite(data, count));
}

static float Policy_Affine(const float *weights, const float *biases, uint32_t row,
                           const float *input, uint16_t width)
{
    const float *coefficients = weights + row * width;
    float sum = 0.0f;
#if defined(ARM_MATH_DSP) || defined(ARM_MATH_CM7) || defined(ARM_MATH_CM4)
    arm_dot_prod_f32(coefficients, input, width, &sum);
#else
    for (uint16_t i = 0; i < width; i++)
    {
        sum += coefficients[i] * input[i];
    }
#endif
    return (biases == nullptr ? sum : sum + biases[row]);
}

static float Policy_Sigmoid(float x)
{
    float decay = expf(-fabsf(x));
    return ((x >= 0.0f ? 1.0f : decay) / (1.0f + decay));
}

static float Policy_Activate(float x, const Struct_Policy_Layer_Desc &layer)
{
    switch (layer.Activation)
    {
    case POLICY_ACT_RELU:
        return (x > 0.0f ? x : 0.0f);
    case POLICY_ACT_ELU:
        return (x >= 0.0f ? x : layer.Elu_Alpha * expm1f(x));
    case POLICY_ACT_TANH:
        return (tanhf(x));
    case POLICY_ACT_SWISH:
        return (x * Policy_Sigmoid(x));
    default:
        return (x);
    }
}

bool Class_Policy_MLP::Init(const Struct_Policy_MLP_Config &config, float *scratch_a,
                            float *scratch_b, uint16_t scratch_capacity)
{
    if (config.Layers == nullptr || config.Layer_Count == 0 ||
        scratch_a == nullptr || scratch_b == nullptr ||
        Policy_Overlap(scratch_a, scratch_capacity, scratch_b, scratch_capacity))
    {
        return (false);
    }
    for (uint8_t i = 0; i < config.Layer_Count; i++)
    {
        const Struct_Policy_Layer_Desc &layer = config.Layers[i];
        if (layer.In_Dim == 0 || layer.Out_Dim == 0 ||
            layer.In_Dim > scratch_capacity || layer.Out_Dim > scratch_capacity ||
            (i != 0 && config.Layers[i - 1].Out_Dim != layer.In_Dim) ||
            layer.Activation > POLICY_ACT_SWISH ||
            Basic_Math_Is_Invalid_Float(layer.Elu_Alpha) ||
            (layer.Activation == POLICY_ACT_ELU && layer.Elu_Alpha <= 0.0f) ||
            !Policy_Finite(layer.Weights, (uint32_t) layer.In_Dim * layer.Out_Dim) ||
            !Policy_Optional_Finite(layer.Biases, layer.Out_Dim))
        {
            return (false);
        }
    }

    uint16_t inputs = config.Layers[0].In_Dim;
    uint16_t outputs = config.Layers[config.Layer_Count - 1].Out_Dim;
    const Struct_Policy_Norm_Desc &norm = config.Obs_Norm;
    const Struct_Policy_Action_Desc &map = config.Action_Map;
    if ((norm.Mean == nullptr) != (norm.Inv_Std == nullptr) ||
        Basic_Math_Is_Invalid_Float(norm.Clip_Limit) ||
        !Policy_Optional_Finite(norm.Mean, inputs) || !Policy_Optional_Finite(norm.Inv_Std, inputs) ||
        !Policy_Optional_Finite(map.Scale, outputs) || !Policy_Optional_Finite(map.Offset, outputs) ||
        !Policy_Optional_Finite(map.Lower, outputs) || !Policy_Optional_Finite(map.Upper, outputs))
    {
        return (false);
    }
    if (map.Lower != nullptr && map.Upper != nullptr)
    {
        for (uint16_t i = 0; i < outputs; i++)
        {
            if (map.Lower[i] > map.Upper[i])
            {
                return (false);
            }
        }
    }

    Config = config;
    Scratch_A = scratch_a;
    Scratch_B = scratch_b;
    return (true);
}

static bool Policy_Fail(float *action, uint16_t count)
{
    if (action != nullptr)
    {
        memset(action, 0, count * sizeof(float));
    }
    return (false);
}

bool Class_Policy_MLP::Infer(const float *obs, uint16_t obs_dim, float *action, uint16_t action_dim) const
{
    if (!Is_Initialized() || obs_dim != Get_Input_Dim() || action_dim != Get_Output_Dim() ||
        action == nullptr || !Policy_Finite(obs, obs_dim))
    {
        return (Policy_Fail(action, action_dim));
    }

    float *input = Scratch_A;
    float *output = Scratch_B;
    const Struct_Policy_Norm_Desc &norm = Config.Obs_Norm;
    for (uint16_t i = 0; i < obs_dim; i++)
    {
        float x = norm.Mean == nullptr ? obs[i] : (obs[i] - norm.Mean[i]) * norm.Inv_Std[i];
        if (Basic_Math_Is_Invalid_Float(x))
        {
            return (Policy_Fail(action, action_dim));
        }
        input[i] = norm.Clip_Limit > 0.0f ? Basic_Math_Constrain(x, -norm.Clip_Limit, norm.Clip_Limit) : x;
    }

    for (uint8_t i = 0; i < Config.Layer_Count; i++)
    {
        const Struct_Policy_Layer_Desc &layer = Config.Layers[i];
        for (uint16_t j = 0; j < layer.Out_Dim; j++)
        {
            float x = Policy_Affine(layer.Weights, layer.Biases, j, input, layer.In_Dim);
            // 饱和激活与动作限幅之前检查溢出, 避免掩盖无效值。
            if (Basic_Math_Is_Invalid_Float(x))
            {
                return (Policy_Fail(action, action_dim));
            }
            output[j] = Policy_Activate(x, layer);
            if (Basic_Math_Is_Invalid_Float(output[j]))
            {
                return (Policy_Fail(action, action_dim));
            }
        }
        float *previous = input;
        input = output;
        output = previous;
    }

    const Struct_Policy_Action_Desc &map = Config.Action_Map;
    for (uint16_t i = 0; i < action_dim; i++)
    {
        float value = input[i] * (map.Scale == nullptr ? 1.0f : map.Scale[i]) +
                      (map.Offset == nullptr ? 0.0f : map.Offset[i]);
        if (Basic_Math_Is_Invalid_Float(value))
        {
            return (Policy_Fail(action, action_dim));
        }
        action[i] = Basic_Math_Constrain(value, map.Lower == nullptr ? -FLT_MAX : map.Lower[i],
                                       map.Upper == nullptr ? FLT_MAX : map.Upper[i]);
    }
    return (true);
}

bool Class_Policy_GRU::Init(const Struct_Policy_GRU_Config &config, float *hidden_state,
                            float *scratch, uint16_t scratch_capacity)
{
    uint32_t rows = 3U * config.Hidden_Dim;
    if (rows == 0 || rows > scratch_capacity || config.Input_Dim == 0 ||
        hidden_state == nullptr || scratch == nullptr ||
        Policy_Overlap(hidden_state, config.Hidden_Dim, scratch, scratch_capacity) ||
        !Policy_Finite(config.W_ih, rows * config.Input_Dim) ||
        !Policy_Finite(config.W_hh, rows * config.Hidden_Dim) ||
        !Policy_Optional_Finite(config.b_ih, rows) || !Policy_Optional_Finite(config.b_hh, rows))
    {
        return (false);
    }
    Config = config;
    Hidden_State = hidden_state;
    Scratch = scratch;
    return (Reset());
}

bool Class_Policy_GRU::Reset(const float *initial_hidden)
{
    if (!Is_Initialized() || !Policy_Optional_Finite(initial_hidden, Config.Hidden_Dim))
    {
        return (false);
    }
    if (initial_hidden == nullptr)
    {
        memset(Hidden_State, 0, Config.Hidden_Dim * sizeof(float));
    }
    else
    {
        memmove(Hidden_State, initial_hidden, Config.Hidden_Dim * sizeof(float));
    }
    return (true);
}

bool Class_Policy_GRU::Step(const float *input, uint16_t input_dim, float *hidden_out)
{
    uint16_t width = Config.Hidden_Dim;
    if (!Is_Initialized() || input_dim != Config.Input_Dim || !Policy_Finite(input, input_dim) ||
        !Policy_Finite(Hidden_State, width) ||
        (hidden_out != nullptr && hidden_out != Hidden_State &&
         Policy_Overlap(Hidden_State, width, hidden_out, width)))
    {
        return (false);
    }

    float *reset = Scratch;
    float *update = reset + width;
    float *next = update + width;
    for (uint32_t row = 0; row < 3U * width; row++)
    {
        float x = Policy_Affine(Config.W_ih, Config.b_ih, row, input, input_dim);
        float h = Policy_Affine(Config.W_hh, Config.b_hh, row, Hidden_State, width);
        if (row < 2U * width)
        {
            float gate = x + h;
            if (Basic_Math_Is_Invalid_Float(gate))
            {
                return (false);
            }
            Scratch[row] = Policy_Sigmoid(gate);
        }
        else
        {
            uint32_t i = row - 2U * width;
            // PyTorch的复位门作用于完整的隐藏仿射项, 包含b_hn。
            float candidate = x + reset[i] * h;
            if (Basic_Math_Is_Invalid_Float(candidate))
            {
                return (false);
            }
            next[i] = (1.0f - update[i]) * tanhf(candidate) + update[i] * Hidden_State[i];
            if (Basic_Math_Is_Invalid_Float(next[i]))
            {
                return (false);
            }
        }
    }

    memcpy(Hidden_State, next, width * sizeof(float));
    if (hidden_out != nullptr && hidden_out != Hidden_State)
    {
        memcpy(hidden_out, Hidden_State, width * sizeof(float));
    }
    return (true);
}
