/**
 * @file alg_basic.cpp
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

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"

#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

// rpm换算到rad/s
const float BASIC_MATH_RPM_TO_RADPS = 2.0f * PI / 60.0f;
// deg换算到rad
const float BASIC_MATH_DEG_TO_RAD = PI / 180.0f;
// 摄氏度换算到开氏度
const float BASIC_MATH_CELSIUS_TO_KELVIN = 273.15f;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 布尔值反转
 *
 * @param Value 布尔值地址
 */
void Basic_Math_Boolean_Logical_Not(bool *Value)
{
    if (!*Value)
    {
        *Value = true;
    }
    else if (*Value)
    {
        *Value = false;
    }
}

/**
 * @brief 16位大小端转换
 *
 * @param Address 地址
 */
void Basic_Math_Endian_Reverse_16(void *Address)
{
    uint8_t *bytes = (uint8_t *) Address;
    const uint8_t high = bytes[0];
    bytes[0] = bytes[1];
    bytes[1] = high;
}

/**
 * @brief 16位大小端转换
 *
 * @param Source 源数据地址
 * @param Destination 目标存储地址（可为空或与 Source 重叠）
 * @return uint16_t 结果
 */
uint16_t Basic_Math_Endian_Reverse_16(void *Source, void *Destination)
{
    const uint8_t *src = (const uint8_t *) Source;
    const uint8_t b0 = src[0];
    const uint8_t b1 = src[1];
    const uint16_t result = (uint16_t) (((uint16_t) b0 << 8) | (uint16_t) b1);

    if (Destination != nullptr)
    {
        uint8_t *dst = (uint8_t *) Destination;
        dst[0] = b1;
        dst[1] = b0;
    }

    return (result);
}

/**
 * @brief 32位大小端转换
 *
 * @param Address 地址
 */
void Basic_Math_Endian_Reverse_32(void *Address)
{
    uint8_t *bytes = (uint8_t *) Address;
    const uint8_t b0 = bytes[0];
    const uint8_t b1 = bytes[1];
    bytes[0] = bytes[3];
    bytes[1] = bytes[2];
    bytes[2] = b1;
    bytes[3] = b0;
}

/**
 * @brief 32位大小端转换
 *
 * @param Source 源数据地址
 * @param Destination 目标存储地址（可为空或与 Source 重叠）
 * @return uint32_t 结果
 */
uint32_t Basic_Math_Endian_Reverse_32(void *Source, void *Destination)
{
    const uint8_t *src = (const uint8_t *) Source;
    const uint8_t b0 = src[0];
    const uint8_t b1 = src[1];
    const uint8_t b2 = src[2];
    const uint8_t b3 = src[3];
    const uint32_t result = ((uint32_t) b0 << 24) |
                            ((uint32_t) b1 << 16) |
                            ((uint32_t) b2 << 8) |
                            (uint32_t) b3;

    if (Destination != nullptr)
    {
        uint8_t *dst = (uint8_t *) Destination;
        dst[0] = b3;
        dst[1] = b2;
        dst[2] = b1;
        dst[3] = b0;
    }

    return (result);
}

/**
 * @brief 求和
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint8_t 结果
 *
 * 以 Length 为 N，按元素位宽累加。
 * \f[
 * s=(\sum_{i=0}^{N-1}a_i)\bmod 2^8
 * \f]
 */
uint8_t Basic_Math_Sum_8(const uint8_t *Address, uint32_t Length)
{
    uint8_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief 求和
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint16_t 结果
 *
 * 以 Length 为 N，按元素位宽累加。
 * \f[
 * s=(\sum_{i=0}^{N-1}a_i)\bmod 2^{16}
 * \f]
 */
uint16_t Basic_Math_Sum_16(const uint16_t *Address, uint32_t Length)
{
    uint16_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief 求和
 *
 * @param Address 起始地址
 * @param Length 被加的数据的数量, 注意不是字节数
 * @return uint32_t 结果
 *
 * 以 Length 为 N，按元素位宽累加。
 * \f[
 * s=(\sum_{i=0}^{N-1}a_i)\bmod 2^{32}
 * \f]
 */
uint32_t Basic_Math_Sum_32(const uint32_t *Address, uint32_t Length)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < Length; i++)
    {
        sum += Address[i];
    }
    return (sum);
}

/**
 * @brief sinc函数的实现
 *
 * @param x 输入
 * @return float 输出
 *
 * 以弧度为自变量，\f$ \epsilon=\mathrm{FLT\_EPSILON} \f$。
 * \f[
 * y=\begin{cases}
 * 1,& |x|\le 2\epsilon\\
 * \sin(x)/x,& |x|>2\epsilon
 * \end{cases}
 * \f]
 */
float Basic_Math_Sinc(float x)
{
    // 分母为0则按极限求法
    if (Basic_Math_Abs(x) <= 2.0f * FLT_EPSILON)
    {
        return (1.0f);
    }

    return (arm_sin_f32(x) / x);
}

/**
 * @brief 将浮点数映射到整型
 *
 * @param x 浮点数
 * @param Float_1 浮点数1
 * @param Float_2 浮点数2
 * @param Int_1 整型1
 * @param Int_2 整型2
 * @return 限幅后的整数，浮点输入无效或输入区间为空时返回 0。
 *
 * 浮点参数有限且两浮点端点相异时，先限制比例，再向零截断；无效参数返回零。
 * \f[
 * \begin{aligned}
 * t&=\min(1,\max(0,(x-F_1)/(F_2-F_1))) \\
 * y&=\operatorname{trunc}(I_1+t(I_2-I_1))
 * \end{aligned}
 * \f]
 */
int32_t Basic_Math_Float_To_Int(float x, float Float_1, float Float_2, int32_t Int_1, int32_t Int_2)
{
    if (Basic_Math_Is_Invalid_Float(x) || Basic_Math_Is_Invalid_Float(Float_1) ||
        Basic_Math_Is_Invalid_Float(Float_2) || Float_2 == Float_1)
    {
        return 0;
    }

    // 双精度容纳完整 float 输入跨度和完整 int32_t 输出跨度。
    const double ratio = ((double) x - (double) Float_1) / ((double) Float_2 - (double) Float_1);
    const double clamped = Basic_Math_Constrain(ratio, 0.0, 1.0);
    return (int32_t) ((double) Int_1 + clamped * ((double) Int_2 - (double) Int_1));
}

/**
 * @brief 将整型映射到浮点数
 *
 * @param x 整型
 * @param Int_1 整型1
 * @param Int_2 整型2
 * @param Float_1 浮点数1
 * @param Float_2 浮点数2
 * @return 映射后的浮点数，区间为空或输出端点无效时返回 0。
 *
 * 整数端点相异且浮点端点有限时允许外推，只在转换为 float 前限制输出；无效参数返回零。
 * \f[
 * \begin{aligned}
 * v&=F_1+(F_2-F_1)(x-I_1)/(I_2-I_1) \\
 * y&=\min(\mathrm{FLT\_MAX},\max(-\mathrm{FLT\_MAX},v))
 * \end{aligned}
 * \f]
 */
float Basic_Math_Int_To_Float(int32_t x, int32_t Int_1, int32_t Int_2, float Float_1, float Float_2)
{
    if (Int_2 == Int_1 || Basic_Math_Is_Invalid_Float(Float_1) || Basic_Math_Is_Invalid_Float(Float_2))
    {
        return 0.0f;
    }

    const double ratio = ((double) x - (double) Int_1) / ((double) Int_2 - (double) Int_1);
    const double out = ratio * ((double) Float_2 - (double) Float_1) + (double) Float_1;
    return (float) Basic_Math_Constrain(out, -(double) FLT_MAX, (double) FLT_MAX);
}

/**
 * @brief 判断浮点数是否为无效浮点数（NaN 或无穷大）
 *
 * @param x 浮点数
 * @return true 为 NaN 或 Inf；false 为有限数（含正负零与次正规数）
 */
bool Basic_Math_Is_Invalid_Float(float x)
{
    uint32_t bits = 0;
    memcpy(&bits, &x, sizeof(bits));

    const uint32_t exp = (bits >> 23) & 0xFF;
    return (exp == 0xFF);
}

/**
 * @brief 求取模归化
 *
 * @param x 传入数据
 * @param modulus 模数
 * @return 返回的归化数, 介于 ±modulus / 2 之间
 *
 * 对正周期 m，先取带符号余数，再平移到半开区间。
 * \f[
 * \begin{aligned}
 * r&=\operatorname{fmod}(x+m/2,m) \\
 * y&=r+m\,\mathbf{1}_{r<0}-m/2,\qquad y\in[-m/2,m/2)
 * \end{aligned}
 * \f]
 */
float Basic_Math_Modulus_Normalization(float x, float modulus)
{
    float tmp;

    tmp = fmodf(x + modulus / 2.0f, modulus);

    if (tmp < 0.0f)
    {
        tmp += modulus;
    }

    return (tmp - modulus / 2.0f);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
