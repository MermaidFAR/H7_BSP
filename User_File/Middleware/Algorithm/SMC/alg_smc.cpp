/**
 * @file alg_smc.cpp
 * @author zzm
 * @brief 线性滑模面与饱和边界层滑模控制
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_smc.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化滑模控制器, 成功后清零输入与输出
 * @param surface_coefficient 滑模面系数, 1/s, 大于0
 * @param k 线性趋近增益, 1/s, 不小于0; 取0时为等速趋近律
 * @param eta 切换趋近增益, 与测量二阶导数同单位, 大于0
 * @param boundary 边界层半宽, 与测量一阶导数同单位, 大于0
 * @param gain 名义输入增益, 单位为测量二阶导数/控制输入, 非零, 允许为负
 * @param out_max 输出绝对值上限, 不小于0, 0为不限制
 * @return 参数有效时返回true, 否则保留原配置和输入输出并返回false
 * @note 理想模型且未饱和时, Eta大于匹配扰动上界可保证边界层外趋近。
 * 边界层内允许存在稳态误差; 离散部署时需按采样周期校验闭环稳定性。
 */
bool Class_SMC::Init(float surface_coefficient, float k, float eta, float boundary, float gain, float out_max)
{
    if (Basic_Math_Is_Invalid_Float(surface_coefficient) ||
        Basic_Math_Is_Invalid_Float(k) ||
        Basic_Math_Is_Invalid_Float(eta) ||
        Basic_Math_Is_Invalid_Float(boundary) ||
        Basic_Math_Is_Invalid_Float(gain) ||
        Basic_Math_Is_Invalid_Float(out_max) ||
        surface_coefficient <= 0.0f || k < 0.0f || eta <= 0.0f ||
        boundary <= 0.0f || gain == 0.0f || out_max < 0.0f)
    {
        return (false);
    }

    float gain_inverse = 1.0f / gain;
    if (Basic_Math_Is_Invalid_Float(gain_inverse))
    {
        return (false);
    }

    Lambda = surface_coefficient;
    K = k;
    Eta = eta;
    Boundary = boundary;
    Gain = gain;
    Gain_Inverse = gain_inverse;
    Out_Max = out_max;

    Target = 0.0f;
    Target_Dot = 0.0f;
    Target_DDot = 0.0f;
    Now = 0.0f;
    Now_Dot = 0.0f;
    Model = 0.0f;
    Surface = 0.0f;
    Out = 0.0f;
    return (true);
}

/**
 * @brief 使用当前状态计算一次控制输出
 * @details u = (目标二阶导数 - Model + Lambda*de/dt + K*s + Eta*sat(s/Boundary)) / Gain。
 * @note 调用前更新目标、测量及模型项; 本函数无时间历史, 由调用方周期调度。
 *
 * Boundary 为边界层宽度 B，Model 为已知模型项 m。K 为零时直接令趋近项为零。
 * \f[
 * \begin{aligned}
 * e&=r-y,\qquad \dot e=\dot r-\dot y,\qquad s=\dot e+\lambda e \\
 * v&=\min(1,\max(-1,s/B)) \\
 * u_*&=(\ddot r-m+\lambda\dot e+Ks+\eta v)/g
 * \end{aligned}
 * \f]
 * 仅当 \f$ U=\mathrm{Out\_Max}>0 \f$ 时将 \f$ u_* \f$ 限制在 \f$ [-U,U] \f$。
 */
void Class_SMC::TIM_Calculate_PeriodElapsedCallback()
{
    float error = Target - Now;
    float error_dot = Target_Dot - Now_Dot;
    Surface = error_dot + Lambda * error;
    float switching = Basic_Math_Constrain(Surface / Boundary, -1.0f, 1.0f);

    const float reaching = (K == 0.0f) ? 0.0f : (K * Surface);
    Out = (Target_DDot - Model + Lambda * error_dot + reaching + Eta * switching) * Gain_Inverse;
    if (Out_Max > 0.0f)
    {
        Out = Basic_Math_Constrain(Out, -Out_Max, Out_Max);
    }
}
