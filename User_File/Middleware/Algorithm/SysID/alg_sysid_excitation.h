/**
 * @file    alg_sysid_excitation.h
 * @author  zzm
 * @brief   系统辨识用伪随机二进制序列（PRBS）与正弦扫频激励
 */

#ifndef ALG_SYSID_EXCITATION_H
#define ALG_SYSID_EXCITATION_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

enum Enum_SysID_Excitation_Mode
{
    SYSID_MODE_NONE = 0,
    SYSID_MODE_PRBS,
    SYSID_MODE_CHIRP_LINEAR,
    SYSID_MODE_CHIRP_LOG
};

enum Enum_SysID_Excitation_State
{
    SYSID_STATE_IDLE = 0,
    SYSID_STATE_RUNNING,
    SYSID_STATE_FINISHED
};

/**
 * @brief 固定采样周期的系统辨识激励源；初始化成功进入空闲态，失败保留原配置
 * @details 时间单位为 s，频率单位为 Hz。按 Step() 调用次数计时，调用方须保持固定周期。
 */
class Class_SysID_Excitation
{
  public:
    /** @brief 配置 16 位 Galois PRBS 序列，每位保持 bit_divider 拍（周期 65535 位）。 */
    bool Init_PRBS(float amplitude, uint16_t bit_divider, float duration_s,
                   float d_t = 0.001f, uint16_t lfsr_seed = 0xACE1U);

    /** @brief 配置线性或对数升频扫频，截止频率严格小于采样频率的 0.45 倍。 */
    bool Init_Chirp(float amplitude, float freq_start_hz, float freq_end_hz,
                    float duration_s, bool log_sweep = false, float d_t = 0.001f);

    /** @brief 从初始种子或零相位重新启动激励。 */
    bool Start();

    /** @brief 立即清零输出并回到空闲态。 */
    void Stop();

    /** @brief 推进一拍；首拍对应 t = 0，在 [0, duration_s) 内输出，到期或空闲时返回 0。 */
    float Step();

    /** @brief 当前激励类型。 */
    inline Enum_SysID_Excitation_Mode Get_Mode() const;
    /** @brief 当前运行状态。 */
    inline Enum_SysID_Excitation_State Get_State() const;
    /** @brief 最近一次输出值。 */
    inline float Get_Out() const;
    /** @brief 当前样本时刻（s），到期后保持设定时长。 */
    inline float Get_Elapsed_Time() const;
    /** @brief 当前执行进度，范围 [0, 1]。 */
    inline float Get_Progress() const;
    /** @brief 是否正在输出激励。 */
    inline bool Is_Running() const;

  private:
    Enum_SysID_Excitation_Mode Mode = SYSID_MODE_NONE;
    Enum_SysID_Excitation_State State = SYSID_STATE_IDLE;
    float Amplitude = 0.0f;
    float Duration = 0.0f;
    float D_T = 0.0f;
    float Out = 0.0f;
    double Elapsed = 0.0;
    bool First_Sample = true;

    uint16_t Seed = 0;
    uint16_t LFSR = 0;
    uint16_t Bit_Divider = 0;
    uint16_t Hold_Count = 0;

    double Phase = 0.0; ///< 单位为周
    double Initial_Increment = 0.0;
    double Increment = 0.0;
    double Increment_Delta = 0.0;
    double Increment_Ratio = 1.0;
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/* Inline function definitions ----------------------------------------------*/

inline Enum_SysID_Excitation_Mode Class_SysID_Excitation::Get_Mode() const
{
    return (Mode);
}

inline Enum_SysID_Excitation_State Class_SysID_Excitation::Get_State() const
{
    return (State);
}

inline float Class_SysID_Excitation::Get_Out() const
{
    return (Out);
}

inline float Class_SysID_Excitation::Get_Elapsed_Time() const
{
    return ((float) Elapsed);
}

inline float Class_SysID_Excitation::Get_Progress() const
{
    return (Duration > 0.0f ? Get_Elapsed_Time() / Duration : 0.0f);
}

inline bool Class_SysID_Excitation::Is_Running() const
{
    return (State == SYSID_STATE_RUNNING);
}

#endif
