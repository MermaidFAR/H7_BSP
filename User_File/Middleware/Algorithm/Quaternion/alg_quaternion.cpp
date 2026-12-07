/**
 * @file alg_quaternion.cpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 四元数计算相关支持库
 * @version 0.1
 * @date 2025-08-22 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#include "alg_quaternion.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/**brief 获取零四元数
 *
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::Zero()
{
    Class_Quaternion_f32 result;
    result[0] = 0.0f;
    result[1] = 0.0f;
    result[2] = 0.0f;
    result[3] = 0.0f;
    return (result);
}

/**
 * @brief 获取单位实四元数
 *
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::Unit_Real()
{
    Class_Quaternion_f32 result;
    result[0] = 1.0f;
    result[1] = 0.0f;
    result[2] = 0.0f;
    result[3] = 0.0f;
    return (result);
}

/**
 * @brief 获取单位虚四元数X
 *
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::Unit_Imaginary_X()
{
    Class_Quaternion_f32 result;
    result[0] = 0.0f;
    result[1] = 1.0f;
    result[2] = 0.0f;
    result[3] = 0.0f;
    return (result);
}

/**
 * @brief 获取单位虚四元数Y
 *
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::Unit_Imaginary_Y()
{
    Class_Quaternion_f32 result;
    result[0] = 0.0f;
    result[1] = 0.0f;
    result[2] = 1.0f;
    result[3] = 0.0f;
    return (result);
}

/**
 * @brief 获取单位虚四元数Z
 *
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::Unit_Imaginary_Z()
{
    Class_Quaternion_f32 result;
    result[0] = 0.0f;
    result[1] = 0.0f;
    result[2] = 0.0f;
    result[3] = 1.0f;
    return (result);
}

/**brief 根据三维向量获取纯四元数
 *
 * @param Vector 三维向量
 * @return Class_Quaternion_f32 纯四元数
 *
 * 按实部在前的顺序将三维向量嵌入纯虚四元数，\f$ (w,x,y,z)=(0,v_x,v_y,v_z) \f$。
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::From_Vector(const Class_Matrix_f32<3, 1> &Vector)
{
    Class_Quaternion_f32 result;
    result[0] = 0.0f;
    result[1] = Vector[0][0];
    result[2] = Vector[1][0];
    result[3] = Vector[2][0];
    return (result);
}

/**
 * @brief 根据 Z-Y-X 欧拉角（偏航、俯仰、横滚，单位弧度）获取四元数
 *
 * 令 c、s 分别为 Yaw、Pitch、Roll 半角的余弦和正弦，下标 y、p、r 分别对应输入元素 0、1、2。
 * \f[
 * \begin{aligned}
 * w&=c_y c_p c_r+s_y s_p s_r \\
 * x&=c_y c_p s_r-s_y s_p c_r \\
 * y&=c_y s_p c_r+s_y c_p s_r \\
 * z&=s_y c_p c_r-c_y s_p s_r
 * \end{aligned}
 * \f]
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::From_Euler_Angle(const Class_Matrix_f32<3, 1> &euler_angle)
{
    const float half_yaw = 0.5f * euler_angle[0][0];
    const float half_pitch = 0.5f * euler_angle[1][0];
    const float half_roll = 0.5f * euler_angle[2][0];
    const float cy = cosf(half_yaw);
    const float sy = sinf(half_yaw);
    const float cp = cosf(half_pitch);
    const float sp = sinf(half_pitch);
    const float cr = cosf(half_roll);
    const float sr = sinf(half_roll);
    return Class_Quaternion_f32(cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr,
                                cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr);
}

/**
 * @brief 根据旋转矩阵获取四元数
 *
 * @param Rotation_Matrix 3x3旋转矩阵
 * @return Class_Quaternion_f32 四元数
 *
 * 正迹分支以实部为主元，R 的行列从零开始编号。
 * \f[
 * \begin{aligned}
 * s&=2\sqrt{1+\operatorname{tr}R},\qquad w=s/4 \\
 * (x,y,z)&=(R_{21}-R_{12},R_{02}-R_{20},R_{10}-R_{01})/s
 * \end{aligned}
 * \f]
 * 非正迹时取最大对角元 i（并列优先 x、再 y），j、k 为后续循环下标。
 * \f[
 * \begin{aligned}
 * s&=2\sqrt{1+R_{ii}-R_{jj}-R_{kk}},\qquad v_i=s/4 \\
 * w&=(R_{kj}-R_{jk})/s \\
 * v_j&=(R_{ij}+R_{ji})/s,\qquad v_k=(R_{ik}+R_{ki})/s
 * \end{aligned}
 * \f]
 * 无效输入或主元尺度未通过检查时返回单位实四元数。
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::From_Rotation_Matrix(const Class_Matrix_f32<3, 3> &Rotation_Matrix)
{
    if (!Rotation_Matrix.Is_Finite())
    {
        return (Namespace_ALG_Quaternion::Unit_Real());
    }

    static constexpr float MIN_PIVOT_SCALE = 1.0e-6f;
    Class_Quaternion_f32 result;
    const float trace = Rotation_Matrix.Get_Trace();

    if (trace > 0.0f)
    {
        const float radicand = trace + 1.0f;
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return (Namespace_ALG_Quaternion::Unit_Real());
        }
        result[0] = 0.25f * s;
        result[1] = (Rotation_Matrix[2][1] - Rotation_Matrix[1][2]) / s;
        result[2] = (Rotation_Matrix[0][2] - Rotation_Matrix[2][0]) / s;
        result[3] = (Rotation_Matrix[1][0] - Rotation_Matrix[0][1]) / s;
    }
    else if (Rotation_Matrix[0][0] >= Rotation_Matrix[1][1] && Rotation_Matrix[0][0] >= Rotation_Matrix[2][2])
    {
        const float radicand = 1.0f + Rotation_Matrix[0][0] - Rotation_Matrix[1][1] - Rotation_Matrix[2][2];
        if (radicand <= 0.0f)
        {
            return (Namespace_ALG_Quaternion::Unit_Real());
        }
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return (Namespace_ALG_Quaternion::Unit_Real());
        }
        result[0] = (Rotation_Matrix[2][1] - Rotation_Matrix[1][2]) / s;
        result[1] = 0.25f * s;
        result[2] = (Rotation_Matrix[0][1] + Rotation_Matrix[1][0]) / s;
        result[3] = (Rotation_Matrix[0][2] + Rotation_Matrix[2][0]) / s;
    }
    else if (Rotation_Matrix[1][1] >= Rotation_Matrix[2][2] && Rotation_Matrix[1][1] >= Rotation_Matrix[0][0])
    {
        const float radicand = 1.0f + Rotation_Matrix[1][1] - Rotation_Matrix[0][0] - Rotation_Matrix[2][2];
        if (radicand <= 0.0f)
        {
            return (Namespace_ALG_Quaternion::Unit_Real());
        }
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return (Namespace_ALG_Quaternion::Unit_Real());
        }
        result[0] = (Rotation_Matrix[0][2] - Rotation_Matrix[2][0]) / s;
        result[1] = (Rotation_Matrix[0][1] + Rotation_Matrix[1][0]) / s;
        result[2] = 0.25f * s;
        result[3] = (Rotation_Matrix[1][2] + Rotation_Matrix[2][1]) / s;
    }
    else
    {
        const float radicand = 1.0f + Rotation_Matrix[2][2] - Rotation_Matrix[0][0] - Rotation_Matrix[1][1];
        if (radicand <= 0.0f)
        {
            return (Namespace_ALG_Quaternion::Unit_Real());
        }
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return (Namespace_ALG_Quaternion::Unit_Real());
        }
        result[0] = (Rotation_Matrix[1][0] - Rotation_Matrix[0][1]) / s;
        result[1] = (Rotation_Matrix[0][2] + Rotation_Matrix[2][0]) / s;
        result[2] = (Rotation_Matrix[1][2] + Rotation_Matrix[2][1]) / s;
        result[3] = 0.25f * s;
    }

    return (result);
}

/**
 * @brief 根据旋转轴与旋转角度获取四元数
 *
 * @param Axis 旋转轴, 单位向量
 * @param Angle 旋转角度, 单位弧度
 * @return Class_Quaternion_f32 四元数
 *
 * \f$ q=(\cos(\theta/2),\,\mathbf a\sin(\theta/2)) \f$；轴向量按传入值使用。
 */
Class_Quaternion_f32 Namespace_ALG_Quaternion::From_Axis_Angle(const Class_Matrix_f32<3, 1> &Axis, float Angle)
{
    Class_Quaternion_f32 result;
    float half_angle = Angle * 0.5f;
    float cos_half_angle = arm_cos_f32(half_angle);
    float sin_half_angle = arm_sin_f32(half_angle);
    result[0] = cos_half_angle;
    result[1] = Axis[0][0] * sin_half_angle;
    result[2] = Axis[1][0] * sin_half_angle;
    result[3] = Axis[2][0] * sin_half_angle;
    return (result);
}

/* Function prototypes -------------------------------------------------------*/

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/