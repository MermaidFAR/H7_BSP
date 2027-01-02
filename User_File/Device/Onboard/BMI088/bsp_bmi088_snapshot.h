/** @file bsp_bmi088_snapshot.h @brief BMI088 矩阵和四元数的数值快照。 */
#ifndef BSP_BMI088_SNAPSHOT_H
#define BSP_BMI088_SNAPSHOT_H

#include "sys_critical.h"

// 两种类型均以 float Data[] 保存全部分量。对象在临界区外构造，只保护分量复制。
template <typename T>
inline T BMI088_Copy_Components(const T &source)
{
    T value;
    SYS_Atomic_Copy_Bytes(value.Data, source.Data, sizeof(value.Data));
    return value;
}

#endif
