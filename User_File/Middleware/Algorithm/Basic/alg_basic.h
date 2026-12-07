/**
 * @file alg_basic.h
 * @author yssickjgd 1345578933@qq.com
 * @brief 一些极其简易的数学
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-11-10 1.1 修改成cpp
 * @date 2025-09-23 2.1 引入NaN判断
 *
 * @copyright Copyright (c) 2023-2025
 *
 */

#ifndef ALG_BASIC_H
#define ALG_BASIC_H

/* Includes ------------------------------------------------------------------*/

#include "arm_math.h"
#include <float.h>

/* Exported macros -----------------------------------------------------------*/

extern const float BASIC_MATH_RPM_TO_RADPS;
extern const float BASIC_MATH_DEG_TO_RAD;
extern const float BASIC_MATH_CELSIUS_TO_KELVIN;

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

void Basic_Math_Boolean_Logical_Not(bool *Value);

void Basic_Math_Endian_Reverse_16(void *Address);

uint16_t Basic_Math_Endian_Reverse_16(void *Source, void *Destination);

void Basic_Math_Endian_Reverse_32(void *Address);

uint32_t Basic_Math_Endian_Reverse_32(void *Source, void *Destination);

/**
 * 以 Length 为 N，按元素位宽累加。
 * \f[
 * s=(\sum_{i=0}^{N-1}a_i)\bmod 2^8
 * \f]
 */
uint8_t Basic_Math_Sum_8(const uint8_t *Address, uint32_t Length);

/**
 * 以 Length 为 N，按元素位宽累加。
 * \f[
 * s=(\sum_{i=0}^{N-1}a_i)\bmod 2^{16}
 * \f]
 */
uint16_t Basic_Math_Sum_16(const uint16_t *Address, uint32_t Length);

/**
 * 以 Length 为 N，按元素位宽累加。
 * \f[
 * s=(\sum_{i=0}^{N-1}a_i)\bmod 2^{32}
 * \f]
 */
uint32_t Basic_Math_Sum_32(const uint32_t *Address, uint32_t Length);

/**
 * 以弧度为自变量，\f$ \epsilon=\mathrm{FLT\_EPSILON} \f$。
 * \f[
 * y=\begin{cases}
 * 1,& |x|\le 2\epsilon\\
 * \sin(x)/x,& |x|>2\epsilon
 * \end{cases}
 * \f]
 */
float Basic_Math_Sinc(float x);

/**
 * 浮点参数有限且两浮点端点相异时，先限制比例，再向零截断；无效参数返回零。
 * \f[
 * \begin{aligned}
 * t&=\min(1,\max(0,(x-F_1)/(F_2-F_1)))  \\
 * y&=\operatorname{trunc}(I_1+t(I_2-I_1))
 * \end{aligned}
 * \f]
 */
int32_t Basic_Math_Float_To_Int(float x, float Float_1, float Float_2, int32_t Int_1, int32_t Int_2);

/**
 * 整数端点相异且浮点端点有限时允许外推，只在转换为 float 前限制输出；无效参数返回零。
 * \f[
 * \begin{aligned}
 * v&=F_1+(F_2-F_1)(x-I_1)/(I_2-I_1)  \\
 * y&=\min(\mathrm{FLT\_MAX},\max(-\mathrm{FLT\_MAX},v))
 * \end{aligned}
 * \f]
 */
float Basic_Math_Int_To_Float(int32_t x, int32_t Int_1, int32_t Int_2, float Float_1, float Float_2);

bool Basic_Math_Is_Invalid_Float(float x);

/**
 * 对正周期 m，先取带符号余数，再平移到半开区间。
 * \f[
 * \begin{aligned}
 * r&=\operatorname{fmod}(x+m/2,m)  \\
 * y&=r+m\,\mathbf{1}_{r<0}-m/2,\qquad y\in[-m/2,m/2)
 * \end{aligned}
 * \f]
 */
float Basic_Math_Modulus_Normalization(float x, float modulus);

/**
 * @brief 限幅函数
 *
 * @tparam Type 类型
 * @param x 传入数据
 * @param Min 最小值
 * @param Max 最大值
 * @return 输出值
 *
 * 有序上下界下，返回 \f$ \min(\mathrm{Max},\max(\mathrm{Min},x)) \f$。
 */
template <typename Type>
Type Basic_Math_Constrain(Type x, Type Min, Type Max)
{
    if (x < Min)
    {
        x = Min;
    }
    else if (x > Max)
    {
        x = Max;
    }
    return (x);
}

/**
 * @brief 限幅函数
 *
 * @tparam Type 类型
 * @param x 传入数据
 * @param Min 最小值
 * @param Max 最大值
 * @return 输出值
 *
 * 有序上下界下，写回并返回 \f$ x'=\min(\mathrm{Max},\max(\mathrm{Min},x)) \f$。
 */
template <typename Type>
Type Basic_Math_Constrain(Type *x, Type Min, Type Max)
{
    if (*x < Min)
    {
        *x = Min;
    }
    else if (*x > Max)
    {
        *x = Max;
    }
    return (*x);
}

/**
 * @brief 求绝对值
 *
 * @tparam Type 类型
 * @param x 传入数据
 * @return Type x的绝对值
 *
 * \f$ |x|=x \ (x>0),\quad |x|=-x \ (x\le0) \f$。
 */
template <typename Type>
Type Basic_Math_Abs(Type x)
{
    return ((x > 0) ? x : -x);
}

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/