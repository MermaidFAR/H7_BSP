/**
 * @file sys_atomic_copy.h
 * @brief 短临界区内的值快照和定长字节复制。
 *
 * 适用于单核上任务和可屏蔽中断共享的普通 RAM。写入方也须一次发布完整数据。
 * 每次调用仅保护一次复制。需要同一时刻的多个字段须合成一份快照或显式持锁。
 * PRIMASK 不阻止 DMA、NMI 和调试器访问，不能代替缓存维护或发布序号校验。
 */
#ifndef SYS_ATOMIC_COPY_H
#define SYS_ATOMIC_COPY_H

#include <sys_critical.h> // 从目标的头文件路径选择硬件原语或主机桩。
#include <string.h>

/** @brief 向指定缓冲区复制普通 RAM 数据块。两端须有效且不重叠，长度直接决定关中断时长。 */
static inline void SYS_Atomic_Copy_Bytes(void *dst, const void *src, size_t bytes)
{
    const uint32_t primask = SYS_Enter_Critical();
    memcpy(dst, src, bytes);
    SYS_Exit_Critical(primask);
}

#ifdef __cplusplus
#include <type_traits>

/**
 * @brief 返回共享左值的独立副本。保留源的 volatile 读取，只允许平凡复制。
 * @note 大结构体和数组请使用 SYS_Atomic_Copy_Bytes 直接复制到目标缓冲区。
 */
template <typename T>
inline typename std::remove_cv<T>::type SYS_Atomic_Copy(T &source)
{
    using Value = typename std::remove_cv<T>::type;
    static_assert(std::is_trivially_copyable<Value>::value &&
                      std::is_trivially_constructible<Value, T &>::value,
                  "SYS_Atomic_Copy requires a trivial copy from the source");
    const uint32_t primask = SYS_Enter_Critical();
    const Value snapshot = source;
    SYS_Exit_Critical(primask);
    return snapshot;
}
#endif

#endif /* SYS_ATOMIC_COPY_H */
