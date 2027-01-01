/**
 * @file alg_rls.cpp
 * @author zzm
 * @brief 定长递推最小二乘辨识
 */

#include "alg_rls.h"

#include <float.h>
#include <math.h>

// 对称矩阵的 Cholesky 分解 P = L Lᵀ。
/**
 * 按行计算下三角因子，从对称矩阵的上三角取值。对角余量必须有限且严格为正。
 * \f[
 * \begin{aligned}
 * t&=P_{ji}-\sum_{k=0}^{j-1}L_{ik}L_{jk},\qquad 0\le j\le i \\
 * L_{ij}&=\begin{cases}
 * \sqrt{t},&i=j\\
 * t/L_{jj},&i>j
 * \end{cases}
 * \end{aligned}
 * \f]
 */
static bool RLS_Cholesky(const double matrix[][RLS_MAX_DIMENSION],
                         double lower[][RLS_MAX_DIMENSION], uint8_t dimension)
{
    for (uint8_t i = 0; i < dimension; i++)
    {
        for (uint8_t j = 0; j <= i; j++)
        {
            double value = matrix[j][i];
            for (uint8_t k = 0; k < j; k++)
            {
                value -= lower[i][k] * lower[j][k];
            }
            if (i == j)
            {
                if (!(value > 0.0) || !isfinite(value))
                {
                    return false;
                }
                lower[i][j] = sqrt(value);
            }
            else
            {
                lower[i][j] = value / lower[j][j];
            }
        }
    }
    return true;
}

bool Class_RLS::Init(uint8_t dimension, float forgetting_factor, float initial_covariance,
                     const float *initial_parameters)
{
    if (dimension == 0 || dimension > RLS_MAX_DIMENSION ||
        !isfinite(forgetting_factor) || forgetting_factor <= 0.0f || forgetting_factor > 1.0f ||
        !isfinite(initial_covariance) || initial_covariance <= 0.0f)
    {
        return (false);
    }

    for (uint8_t i = 0; i < dimension; i++)
    {
        if (initial_parameters != NULL && !isfinite(initial_parameters[i]))
        {
            return (false);
        }
    }

    Dimension = dimension;
    Forgetting_Factor = forgetting_factor;
    Initial_Covariance = initial_covariance;
    for (uint8_t i = 0; i < RLS_MAX_DIMENSION; i++)
    {
        Initial_Parameters[i] = i < dimension && initial_parameters != NULL ? initial_parameters[i] : 0.0f;
    }
    Initialized_Flag = true;
    Reset();
    return (true);
}

bool Class_RLS::Update(const float *features, float measurement)
{
    return Update_Sample(features, measurement, false);
}

bool Class_RLS::Update_Directional(const float *features, float measurement)
{
    return Update_Sample(features, measurement, true);
}

/**
 * 令 φ 为 features，y 为 measurement，λ 为遗忘因子，p₀ 为 Initial_Covariance。通常取先验 \f$ P_*=P \f$。仅在方向遗忘模式且满足以下激励门限时膨胀先验。
 * \f[
 * \begin{aligned}
 * \lambda&<1,\qquad p_0\|\phi\|^2\ge1-\lambda \\
 * Lz&=\phi,\qquad LL^T=P \\
 * P_*&=P+\frac{1-\lambda}{\lambda}\frac{\phi\phi^T}{z^Tz}
 * \end{aligned}
 * \f]
 * 均匀遗忘取 \f$ \lambda_{\rm update}=\lambda \f$，方向遗忘取 \f$ \lambda_{\rm update}=1 \f$。候选参数和协方差通过检查后一起写回。
 * \f[
 * \begin{aligned}
 * v&=P_*\phi,\qquad d=\lambda_{\rm update}+\phi^Tv \\
 * \theta^+&=\theta+v(y-\phi^T\theta)/d \\
 * P^+&=\big[(P_*+P_*^T)/2-vv^T/d\big]/\lambda_{\rm update}
 * \end{aligned}
 * \f]
 */
bool Class_RLS::Update_Sample(const float *features, float measurement, bool directional)
{
    if (!Initialized_Flag || features == NULL || !isfinite(measurement))
    {
        return (false);
    }

    double feature_norm_squared = 0.0;
    for (uint8_t i = 0; i < Dimension; i++)
    {
        if (!isfinite(features[i]))
        {
            return false;
        }
        feature_norm_squared += (double) features[i] * (double) features[i];
    }

    double covariance_feature[RLS_MAX_DIMENSION] = {};
    double new_parameters[RLS_MAX_DIMENSION];
    double new_covariance[RLS_MAX_DIMENSION][RLS_MAX_DIMENSION];
    const double (*prior)[RLS_MAX_DIMENSION] = Covariance;
    // φᵀφ 是该观测沿自身方向增加的精度，(1-λ)/P0 是初始精度的一次遗忘量。
    if (directional && Forgetting_Factor < 1.0 &&
        Initial_Covariance * feature_norm_squared >= 1.0 - Forgetting_Factor)
    {
        double lower[RLS_MAX_DIMENSION][RLS_MAX_DIMENSION];
        if (!RLS_Cholesky(Covariance, lower, Dimension))
        {
            return false;
        }
        // 解 L z = φ，得到 φᵀ P⁻¹ φ = zᵀz。观测只有一行，无需求逆或 SVD。
        double whitened[RLS_MAX_DIMENSION];
        double information = 0.0;
        for (uint8_t i = 0; i < Dimension; i++)
        {
            double value = features[i];
            for (uint8_t j = 0; j < i; j++)
            {
                value -= lower[i][j] * whitened[j];
            }
            whitened[i] = value / lower[i][i];
            information += whitened[i] * whitened[i];
        }
        if (!(information > 0.0) || !isfinite(information))
        {
            return false;
        }
        // SIFt-RLS 式 (28)：测量前只沿 φ 增加协方差。
        const double direction_scale = ((1.0 - Forgetting_Factor) / Forgetting_Factor) / information;
        for (uint8_t i = 0; i < Dimension; i++)
        {
            for (uint8_t j = i; j < Dimension; j++)
            {
                const double value = Covariance[i][j] + direction_scale * (double) features[i] * (double) features[j];
                new_covariance[i][j] = value;
                new_covariance[j][i] = value;
            }
        }
        prior = new_covariance;
    }

    double prediction = 0.0;
    const double uniform_forgetting = directional ? 1.0 : Forgetting_Factor;
    double quad = 0.0;
    for (uint8_t i = 0; i < Dimension; i++)
    {
        prediction += (double) features[i] * Parameters[i];
        for (uint8_t j = 0; j < Dimension; j++)
        {
            covariance_feature[i] += prior[i][j] * (double) features[j];
        }
        quad += (double) features[i] * covariance_feature[i];
    }
    const double denominator = uniform_forgetting + quad;
    // 防止 λ 在 λ + φᵀPφ 中被浮点舍入吞没，避免秩一减法退化为奇异矩阵。
    if (!isfinite(quad) || quad < 0.0 || !isfinite(denominator) || !(denominator > quad))
    {
        return false;
    }

    const double correction = ((double) measurement - prediction) / denominator;
    const double inverse_forgetting = 1.0 / uniform_forgetting;
    for (uint8_t i = 0; i < Dimension; i++)
    {
        new_parameters[i] = Parameters[i] + covariance_feature[i] * correction;
        const double gain = covariance_feature[i] / denominator;
        for (uint8_t j = i; j < Dimension; j++)
        {
            // 取更新矩阵及其转置的平均，只计算一次对称的秩一修正。
            const double symmetric = 0.5 * prior[i][j] + 0.5 * prior[j][i];
            const double value = (symmetric - gain * covariance_feature[j]) * inverse_forgetting;
            new_covariance[i][j] = value;
            new_covariance[j][i] = value;
        }
    }

    // 轻量核对候选协方差有限、对角为正、主子式严格正定及参数可由 float 返回，省去每步 Cholesky 验算。
    for (uint8_t i = 0; i < Dimension; i++)
    {
        if (!isfinite(new_covariance[i][i]) || !(new_covariance[i][i] > 0.0) ||
            !(fabs(new_parameters[i]) <= (double) FLT_MAX))
        {
            return false;
        }
    }
    for (uint8_t i = 0; i < Dimension; i++)
    {
        for (uint8_t j = i + 1; j < Dimension; j++)
        {
            const double off = new_covariance[i][j];
            const double r_ij = off / new_covariance[i][i];
            const double r_ji = off / new_covariance[j][j];
            if (!isfinite(off) || !(r_ij * r_ji < 1.0))
            {
                return false;
            }
        }
    }

    for (uint8_t i = 0; i < Dimension; i++)
    {
        Parameters[i] = new_parameters[i];
        for (uint8_t j = 0; j < Dimension; j++)
        {
            Covariance[i][j] = new_covariance[i][j];
        }
    }
    return (true);
}

/**
 * 有效维数内恢复 \f$ \theta=\theta_0,\ P=p_0 I \f$；超出该维数的协方差行列置零。
 */
void Class_RLS::Reset()
{
    if (!Initialized_Flag)
    {
        return;
    }

    for (uint8_t i = 0; i < RLS_MAX_DIMENSION; i++)
    {
        Parameters[i] = Initial_Parameters[i];
        for (uint8_t j = 0; j < RLS_MAX_DIMENSION; j++)
        {
            Covariance[i][j] = i == j && i < Dimension ? Initial_Covariance : 0.0;
        }
    }
}

bool Class_RLS::Get_Parameters(float *out, uint8_t capacity) const
{
    if (!Initialized_Flag || out == NULL || capacity < Dimension)
    {
        return (false);
    }
    for (uint8_t i = 0; i < Dimension; i++)
    {
        out[i] = (float) Parameters[i];
    }
    return (true);
}

float Class_RLS::Get_Parameter(uint8_t index) const
{
    if (!Initialized_Flag || index >= Dimension)
    {
        return (0.0f);
    }
    return ((float) Parameters[index]);
}

uint8_t Class_RLS::Get_Dimension() const
{
    return (Dimension);
}

bool Class_RLS::Get_Initialized_Flag() const
{
    return (Initialized_Flag);
}
