/**
 * @file    sys_cli.h
 * @author  zzm
 * @brief   CDC1 / RTT 调试命令与控制任务接口
 */

#ifndef SYS_CLI_H
#define SYS_CLI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif
    /** @brief 输出写回调；数据在回调返回前有效，单段不超过 512 B。 */
    typedef void (*Sys_CLI_Write_Callback)(const uint8_t *data, uint16_t length);

    /** @brief 非阻塞单字节读取回调，无数据返回 -1（默认使用 RTT 通道 0）。 */
    typedef int (*Sys_CLI_Read_Callback)(void);

#ifdef __cplusplus
    bool Sys_CLI_Init(Sys_CLI_Write_Callback custom_writer = nullptr, Sys_CLI_Read_Callback reader = nullptr);
#else
    bool Sys_CLI_Init(Sys_CLI_Write_Callback custom_writer, Sys_CLI_Read_Callback reader);
#endif

    /** @brief 两个入口共用单生产者队列；初始化后仅从 CDC1 接收回调投递。 */
    void Sys_CLI_Feed_Rx_ISR(const uint8_t *data, uint16_t length);
    void Sys_CLI_Feed_Rx(const uint8_t *data, uint16_t length);
    void Sys_CLI_Process(void);

    /** @brief 仅由 ControlTask 调用；停机或失能时立即清零并终止激励。 */
    float Sys_CLI_Step_SysID_1kHz(bool safe_to_run, bool *active_out);
#ifdef __cplusplus
}

// 适配 BSP 的可写 USB_Callback 签名，保留只读 C 接口。
inline void Sys_CLI_Feed_Rx(uint8_t *data, uint16_t length)
{
    Sys_CLI_Feed_Rx_ISR(data, length);
}
#endif

#endif /* SYS_CLI_H */
