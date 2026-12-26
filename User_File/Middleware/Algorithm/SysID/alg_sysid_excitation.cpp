/**
 * @file alg_sysid_excitation.cpp
 * @author zzm
 * @brief 系统辨识激励源
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_sysid_excitation.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

static bool SysID_Positive(float x)
{
    return (!Basic_Math_Is_Invalid_Float(x) && x > 0.0f);
}

bool Class_SysID_Excitation::Init_PRBS(float amplitude, uint16_t bit_divider, float duration_s,
                                       float d_t, uint16_t lfsr_seed)
{
    if (!SysID_Positive(amplitude) || !SysID_Positive(duration_s) || !SysID_Positive(d_t) ||
        bit_divider == 0 || lfsr_seed == 0)
    {
        return (false);
    }
    Stop();
    Mode = SYSID_MODE_PRBS;
    Amplitude = amplitude;
    Duration = duration_s;
    D_T = d_t;
    Bit_Divider = bit_divider;
    Seed = lfsr_seed;
    return (true);
}

bool Class_SysID_Excitation::Init_Chirp(float amplitude, float freq_start_hz, float freq_end_hz,
                                        float duration_s, bool log_sweep, float d_t)
{
    if (!SysID_Positive(amplitude) || !SysID_Positive(duration_s) || !SysID_Positive(d_t) ||
        !SysID_Positive(freq_start_hz) || !SysID_Positive(freq_end_hz) ||
        freq_start_hz > freq_end_hz || freq_end_hz >= 0.45f / d_t)
    {
        return (false);
    }
    Stop();
    Mode = log_sweep ? SYSID_MODE_CHIRP_LOG : SYSID_MODE_CHIRP_LINEAR;
    Amplitude = amplitude;
    Duration = duration_s;
    D_T = d_t;

    // 精确积分每拍频率。线性扫频的相位增量为等差数列, 对数扫频为等比数列。
    double dt = (double) d_t;
    double start = (double) freq_start_hz;
    double end = (double) freq_end_hz;
    double fraction = dt / (double) duration_s;
    Initial_Increment = start * dt;
    Increment_Delta = 0.0;
    Increment_Ratio = 1.0;
    if (duration_s > d_t && end > start)
    {
        if (log_sweep)
        {
            double rate = log(end / start) * fraction;
            Initial_Increment *= expm1(rate) / rate;
            Increment_Ratio = exp(rate);
        }
        else
        {
            Increment_Delta = (end - start) * fraction * dt;
            Initial_Increment += 0.5 * Increment_Delta;
        }
    }
    return (true);
}

bool Class_SysID_Excitation::Start()
{
    if (Mode == SYSID_MODE_NONE)
    {
        return (false);
    }
    Stop();
    Phase = 0.0;
    Increment = Initial_Increment;
    LFSR = Seed;
    Hold_Count = 0;
    First_Sample = true;
    State = SYSID_STATE_RUNNING;
    return (true);
}

void Class_SysID_Excitation::Stop()
{
    State = SYSID_STATE_IDLE;
    Elapsed = 0.0;
    Out = 0.0f;
}

float Class_SysID_Excitation::Step()
{
    if (!Is_Running())
    {
        return (0.0f);
    }

    if (!First_Sample)
    {
        Elapsed += (double) D_T;
    }
    First_Sample = false;
    // 按配置的float时间精度判断终点, 避免整拍时长因舍入多输出一拍。
    if (Elapsed >= (double) Duration || Get_Elapsed_Time() >= Duration)
    {
        Elapsed = (double) Duration;
        State = SYSID_STATE_FINISHED;
        Out = 0.0f;
        return (Out);
    }

    if (Mode == SYSID_MODE_PRBS)
    {
        uint16_t bit = LFSR & 1U;
        Out = bit != 0 ? Amplitude : -Amplitude;
        if (++Hold_Count == Bit_Divider)
        {
            Hold_Count = 0;
            // x^16 + x^14 + x^13 + x^11 + 1, 最低位先输出。
            LFSR = (LFSR >> 1) ^ (bit != 0 ? 0xB400U : 0U);
        }
    }
    else
    {
        Out = Amplitude * sinf((float) (6.28318530717958647693 * Phase));
        Phase += Increment;
        if (Phase >= 1.0)
        {
            Phase -= 1.0;
        }
        Increment = Increment * Increment_Ratio + Increment_Delta;
    }
    return (Out);
}
