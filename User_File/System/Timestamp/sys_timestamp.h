/**
 * @file sys_timestamp.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 时间计算相关支持库
 * @version 0.1
 * @date 2025-08-16 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef SYS_TIMESTAMP_H
#define SYS_TIMESTAMP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief C 和 C++ 统一的当前时间入口。返回 TIM5 启动后的整数微秒。
 *  @note System_Init 绑定并启动 TIM5 后使用。计算间隔请先做 uint64_t 减法。
 *        需要本轮控制起点时使用 SYS_Control.Get_Cycle_Start_us()。
 */
uint64_t SYS_Timestamp_Get_Microsecond(void);

#ifdef __cplusplus
}

#include "tim.h"
#include <math.h>

/** @brief 维护 TIM5 溢出次数的时钟对象。TIM5 以 1 MHz 计数，ARR 为 3599999999。 */
class Class_Timestamp
{
  public:
    void Init(TIM_HandleTypeDef *htim);

    // 兼容已有 C++ 工程和独立时钟实例。全局时间统一用 SYS_Timestamp_Get_Microsecond()。
    inline uint64_t Get_Now_Microsecond() const { return Calculate_Timestamp(); }
    /** @deprecated 旧的无单位别名，返回值为微秒。 */
    inline uint64_t Get_Current_Timestamp() const { return Get_Now_Microsecond(); }

    // float 换算仅用于显示。长时间运行时无法精确表达相邻微秒。
    inline float Get_Now_Second() const { return (float) Get_Now_Microsecond() / 1000000.0f; }
    inline float Get_Now_Millisecond() const { return (float) Get_Now_Microsecond() / 1000.0f; }

    void TIM_3600s_PeriodElapsedCallback();

  protected:
    TIM_HandleTypeDef *TIM_Handler = nullptr;
    volatile uint32_t TIM_Overflow_Count = 0;
    static constexpr uint64_t TIM_PERIOD_US = 3600000000ULL;
    uint64_t Calculate_Timestamp() const;
};

/**
 * @brief Reusable, 时间对象, 可以为负数
 *
 */
class Class_Time
{
  public:
    // 构造函数
    Class_Time()
    {
        Microsecond = 0;
    }

    explicit Class_Time(int64_t microsecond)
    {
        Microsecond = microsecond;
    }

    Class_Time(int32_t second, int16_t millisecond, int16_t microsecond)
    {
        Microsecond = (int64_t) (second) * 1000000LL + (int64_t) (millisecond) * 1000LL + (int64_t) (microsecond);
    }

    // 复制构造函数
    Class_Time(const Class_Time &Time)
    {
        Microsecond = Time.Microsecond;
    }

    // 移动构造函数
    Class_Time(Class_Time &&Time) noexcept
    {
        Microsecond = Time.Microsecond;
    }

    // 析构函数
    ~Class_Time() = default;

    // 复制赋值函数
    Class_Time &operator=(const Class_Time &Time)
    {
        if (this != &Time)
        {
            Microsecond = Time.Microsecond;
        }
        return (*this);
    }

    // 移动赋值函数
    Class_Time &operator=(Class_Time &&Time) noexcept
    {
        Microsecond = Time.Microsecond;
        return (*this);
    }

    inline Class_Time operator+(const Class_Time &Time) const
    {
        return (Class_Time(Microsecond + Time.Get_Microsecond()));
    }

    inline Class_Time operator-(const Class_Time &Time) const
    {
        return (Class_Time(Microsecond - Time.Get_Microsecond()));
    }

    inline Class_Time operator*(float value) const
    {
        return Class_Time(isfinite(value) ? Saturate_Microseconds((float) Microsecond * value) : 0);
    }

    inline friend Class_Time operator*(float value, const Class_Time &Time)
    {
        return Time * value;
    }

    inline Class_Time operator/(float value) const
    {
        return Class_Time(isfinite(value) && value != 0.0f ? Saturate_Microseconds((float) Microsecond / value) : 0);
    }

    inline Class_Time &operator+=(const Class_Time &Time)
    {
        Microsecond += Time.Get_Microsecond();
        return (*this);
    }

    inline Class_Time &operator-=(const Class_Time &Time)
    {
        Microsecond -= Time.Get_Microsecond();
        return (*this);
    }

    inline Class_Time &operator*=(float value)
    {
        Microsecond = (*this * value).Microsecond;
        return (*this);
    }

    inline Class_Time &operator/=(float value)
    {
        Microsecond = (*this / value).Microsecond;
        return (*this);
    }

    inline bool operator>(const Class_Time &Time) const
    {
        return (Microsecond > Time.Get_Microsecond());
    }

    inline bool operator<(const Class_Time &Time) const
    {
        return (Microsecond < Time.Get_Microsecond());
    }

    inline bool operator>=(const Class_Time &Time) const
    {
        return (Microsecond >= Time.Get_Microsecond());
    }

    inline bool operator<=(const Class_Time &Time) const
    {
        return (Microsecond <= Time.Get_Microsecond());
    }

    inline bool operator==(const Class_Time &Time) const
    {
        return (Microsecond == Time.Get_Microsecond());
    }

    inline bool operator!=(const Class_Time &Time) const
    {
        return (Microsecond != Time.Get_Microsecond());
    }

    inline float Get_Second() const;

    inline float Get_Millisecond() const;

    inline int64_t Get_Microsecond() const;

  protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 读变量

    // 微秒
    int64_t Microsecond = 0;

    // 写变量

    // 读写变量

    // 内部函数
    static int64_t Saturate_Microseconds(float value)
    {
        if (value >= 0x1p63f)
        {
            return INT64_MAX;
        }
        if (value <= -0x1p63f)
        {
            return INT64_MIN;
        }
        return (int64_t) value;
    }
};

/* Exported variables --------------------------------------------------------*/

extern Class_Timestamp SYS_Timestamp;

// 短延时采用忙等，任务周期等待请使用 RTOS 或 Class_Sys_Period。
namespace Namespace_SYS_Timestamp
{
void Delay_Second(uint32_t Second);

void Delay_Millisecond(uint32_t Millisecond);

void Delay_Microsecond(uint32_t Microsecond);
} // namespace Namespace_SYS_Timestamp

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取时间, 单位秒
 *
 * @return float 时间, 单位秒
 */
inline float Class_Time::Get_Second() const
{
    return ((float) Microsecond / 1000000.0f);
}

/**
 * @brief 获取时间, 单位毫秒
 *
 * @return float 时间, 单位毫秒
 */
inline float Class_Time::Get_Millisecond() const
{
    return ((float) Microsecond / 1000.0f);
}

/**
 * @brief 获取时间, 单位微秒
 *
 * @return int64_t 时间, 单位微秒
 */
inline int64_t Class_Time::Get_Microsecond() const
{
    return (Microsecond);
}

#endif /* __cplusplus */
#endif /* SYS_TIMESTAMP_H */

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
