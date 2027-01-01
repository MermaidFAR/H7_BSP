/**
 * @file    alg_policy.h
 * @author  zzm
 * @brief   连续控制策略的定长前馈与循环推理
 */

#ifndef ALG_POLICY_H
#define ALG_POLICY_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

enum Enum_Policy_Activation : uint8_t
{
    POLICY_ACT_LINEAR = 0,
    POLICY_ACT_RELU,
    POLICY_ACT_ELU,
    POLICY_ACT_TANH,
    POLICY_ACT_SWISH
};

struct Struct_Policy_Layer_Desc
{
    const float *Weights = nullptr; ///< 行优先权重矩阵 [Out_Dim][In_Dim]
    const float *Biases = nullptr;  ///< 偏置向量 [Out_Dim]，空指针表示全零
    uint16_t In_Dim = 0;
    uint16_t Out_Dim = 0;
    Enum_Policy_Activation Activation = POLICY_ACT_LINEAR;
    float Elu_Alpha = 1.0f;
};

struct Struct_Policy_Norm_Desc
{
    const float *Mean = nullptr;    ///< 与 Inv_Std 成对提供，长度为输入维数
    const float *Inv_Std = nullptr;
    float Clip_Limit = 0.0f;        ///< 正值启用对称限幅
};

struct Struct_Policy_Action_Desc
{
    const float *Scale = nullptr;   ///< 各数组长度为输出维数，默认比例 1、偏置 0、无限幅
    const float *Offset = nullptr;
    const float *Lower = nullptr;
    const float *Upper = nullptr;
};

struct Struct_Policy_MLP_Config
{
    const Struct_Policy_Layer_Desc *Layers = nullptr;
    uint8_t Layer_Count = 0;
    Struct_Policy_Norm_Desc Obs_Norm;
    Struct_Policy_Action_Desc Action_Map;
};

/**
 * @brief 多层全连接策略，依次执行观测标准化、网络推理及动作映射
 * @details 调用方须保证层表与参数数组在运行期内只读有效。两块工作区独占，
 *          不可与参数或输入输出重叠，且不可并发推理；容量均以 float 元素计。
 */
class Class_Policy_MLP
{
  public:
    /** @brief 两块工作区各容纳最宽层；校验失败保留原配置。 */
    bool Init(const Struct_Policy_MLP_Config &config, float *scratch_a,
              float *scratch_b, uint16_t scratch_capacity);

    /** @brief 执行前向推理；失败时将非空 action 的 action_dim 个元素清零。 */
    bool Infer(const float *obs, uint16_t obs_dim, float *action, uint16_t action_dim) const;

    /** @brief 是否已绑定有效配置。 */
    inline bool Is_Initialized() const;
    /** @brief 输入维数。 */
    inline uint16_t Get_Input_Dim() const;
    /** @brief 动作维数。 */
    inline uint16_t Get_Output_Dim() const;
    /** @brief 全连接层数。 */
    inline uint8_t Get_Layer_Count() const;

  private:
    Struct_Policy_MLP_Config Config;
    float *Scratch_A = nullptr;
    float *Scratch_B = nullptr;
};

/**
 * @brief PyTorch GRUCell 单层参数（I 为输入维数，H 为隐藏维数）
 * @details 按行优先连续存储，三组门顺序均为 [r, z, n]，两组偏置可分别省略。
 */
struct Struct_Policy_GRU_Config
{
    const float *W_ih = nullptr; ///< weight_ih [3*H][I]
    const float *W_hh = nullptr; ///< weight_hh [3*H][H]
    const float *b_ih = nullptr; ///< bias_ih [3*H]
    const float *b_hh = nullptr; ///< bias_hh [3*H]，候选门偏置位于复位门内
    uint16_t Input_Dim = 0;
    uint16_t Hidden_Dim = 0;
};

/**
 * @brief 单步循环策略，调用方持有只读参数与独占的状态和工作区（不可并发）
 */
class Class_Policy_GRU
{
  public:
    /** @brief 初始化并清零 H 个隐藏状态；工作区至少容纳 3*H 个 float 且与状态分离。 */
    bool Init(const Struct_Policy_GRU_Config &config, float *hidden_state,
              float *scratch, uint16_t scratch_capacity);

    /** @brief 恢复指定的有限初始状态，传入空指针时清零状态。 */
    bool Reset(const float *initial_hidden = nullptr);

    /** @brief 单步更新；整步有效才提交状态并可选复制 H 个输出，输入输出不得占用工作区。 */
    bool Step(const float *input, uint16_t input_dim, float *hidden_out = nullptr);

    /** @brief 是否已绑定有效配置。 */
    inline bool Is_Initialized() const;
    /** @brief 输入维数。 */
    inline uint16_t Get_Input_Dim() const;
    /** @brief 隐藏状态维数。 */
    inline uint16_t Get_Hidden_Dim() const;
    /** @brief 当前隐藏状态的只读指针，未初始化时为空。 */
    inline const float *Get_Hidden_State() const;

  private:
    Struct_Policy_GRU_Config Config;
    float *Hidden_State = nullptr;
    float *Scratch = nullptr;
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/* Inline function definitions ----------------------------------------------*/

inline bool Class_Policy_MLP::Is_Initialized() const
{
    return (Config.Layer_Count != 0);
}

inline uint16_t Class_Policy_MLP::Get_Input_Dim() const
{
    return (Is_Initialized() ? Config.Layers[0].In_Dim : 0);
}

inline uint16_t Class_Policy_MLP::Get_Output_Dim() const
{
    return (Is_Initialized() ? Config.Layers[Config.Layer_Count - 1].Out_Dim : 0);
}

inline uint8_t Class_Policy_MLP::Get_Layer_Count() const
{
    return (Config.Layer_Count);
}

inline bool Class_Policy_GRU::Is_Initialized() const
{
    return (Hidden_State != nullptr);
}

inline uint16_t Class_Policy_GRU::Get_Input_Dim() const
{
    return (Config.Input_Dim);
}

inline uint16_t Class_Policy_GRU::Get_Hidden_Dim() const
{
    return (Config.Hidden_Dim);
}

inline const float *Class_Policy_GRU::Get_Hidden_State() const
{
    return (Hidden_State);
}

#endif
