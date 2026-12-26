/**
 * @file alg_policy.h
 * @author zzm
 * @brief 连续控制策略的定长前馈与循环推理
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
    const float *Weights = nullptr; ///< 行优先 [Out_Dim][In_Dim]
    const float *Biases = nullptr;  ///< [Out_Dim], 空指针表示全零
    uint16_t In_Dim = 0;
    uint16_t Out_Dim = 0;
    Enum_Policy_Activation Activation = POLICY_ACT_LINEAR;
    float Elu_Alpha = 1.0f;
};

struct Struct_Policy_Norm_Desc
{
    const float *Mean = nullptr;    ///< 与Inv_Std成对提供, 长度为输入维数
    const float *Inv_Std = nullptr;
    float Clip_Limit = 0.0f;        ///< 正值启用对称限幅
};

struct Struct_Policy_Action_Desc
{
    const float *Scale = nullptr;  ///< 各数组长度为输出维数, 默认比例1、偏置0、无限幅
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
 * @author zzm
 * @brief 多层全连接策略, 依次执行观测标准化、网络推理及动作映射
 * @details 调用方保持层表和参数数组有效且只读。工作区独占, 不与参数或输入输出重叠。
 * 同一工作区不可并发推理。所有容量均以float元素计。
 */
class Class_Policy_MLP
{
  public:
    /** @author zzm @brief 两块工作区各容纳最宽层, 校验失败保留原配置。 */
    bool Init(const Struct_Policy_MLP_Config &config, float *scratch_a,
              float *scratch_b, uint16_t scratch_capacity);

    /** @author zzm @brief 失败时将非空action指向的action_dim个元素全部清零。 */
    bool Infer(const float *obs, uint16_t obs_dim, float *action, uint16_t action_dim) const;

    /** @author zzm @brief 是否已绑定有效配置。 */
    inline bool Is_Initialized() const;
    /** @author zzm @brief 输入维数。 */
    inline uint16_t Get_Input_Dim() const;
    /** @author zzm @brief 动作维数。 */
    inline uint16_t Get_Output_Dim() const;
    /** @author zzm @brief 全连接层数。 */
    inline uint8_t Get_Layer_Count() const;

  private:
    Struct_Policy_MLP_Config Config;
    float *Scratch_A = nullptr;
    float *Scratch_B = nullptr;
};

/**
 * @author zzm
 * @brief PyTorch GRUCell单层参数, I为输入维数, H为隐藏维数
 * @details 按行优先连续存储, 三组门顺序均为[r, z, n], 两组偏置可分别省略。
 */
struct Struct_Policy_GRU_Config
{
    const float *W_ih = nullptr; ///< weight_ih [3*H][I]
    const float *W_hh = nullptr; ///< weight_hh [3*H][H]
    const float *b_ih = nullptr; ///< bias_ih [3*H]
    const float *b_hh = nullptr; ///< bias_hh [3*H], 候选项偏置在复位门内
    uint16_t Input_Dim = 0;
    uint16_t Hidden_Dim = 0;
};

/**
 * @author zzm
 * @brief 单步循环策略, 调用方持有只读参数与独占的状态和工作区, 不可并发
 */
class Class_Policy_GRU
{
  public:
    /** @author zzm @brief 成功后清零H个状态, 工作区至少3*H个float, 与状态分离。 */
    bool Init(const Struct_Policy_GRU_Config &config, float *hidden_state,
              float *scratch, uint16_t scratch_capacity);

    /** @author zzm @brief 恢复指定的有限状态或全零状态。 */
    bool Reset(const float *initial_hidden = nullptr);

    /** @author zzm @brief 整步有效才更新状态并可选复制H个输出。输入输出不得占用工作区。 */
    bool Step(const float *input, uint16_t input_dim, float *hidden_out = nullptr);

    /** @author zzm @brief 是否已绑定有效配置。 */
    inline bool Is_Initialized() const;
    /** @author zzm @brief 输入维数。 */
    inline uint16_t Get_Input_Dim() const;
    /** @author zzm @brief 隐藏状态维数。 */
    inline uint16_t Get_Hidden_Dim() const;
    /** @author zzm @brief 当前状态的只读指针, 未初始化时为空。 */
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
