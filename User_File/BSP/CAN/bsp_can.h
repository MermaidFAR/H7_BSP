/**
 ******************************************************************************
 * @file    bsp_can.h
 * @brief   板级支持包：CAN 总线驱动
 * @details
 * 接收方向使用 (FDCAN 句柄, CAN ID) 作为回调注册键。
 * 一次性命令按总线分别排队。普通管理命令用 CAN_Tx_Submit，运动或使能命令用 CAN_Tx_SubmitMotion。
 * 周期槽按同一 (FDCAN, CAN ID) 保留最新帧。CAN_Tx_Perform 取发布时间，
 * CAN_Tx_PerformStamped 沿用计算时间，CAN_Tx_PerformSafe 仅接受协议规定的全零停机帧。
 * @author  zzm
 * @date    2026-05-18
 * @version v2.1
 ******************************************************************************
 */
#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "fdcan.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** Classic CAN 单帧允许的最大数据长度。 */
#define FDCAN_MAX_PAYLOAD (8)

#ifndef MAX_CAN_CALLBACKS
#define MAX_CAN_CALLBACKS 32U
#endif

#define BSP_CAN_TX_READY_FLAG (1U << 0)
#define CAN_TX_SLOT_MAX_AGE_US 20000U

    /**
     * @brief CAN 接收回调类型。
     * @param hfdcan 实际收到该帧的 FDCAN 句柄。
     * @param id 接收到的标准帧 ID。
     * @param data 接收数据，只读且仅在本次回调执行期间有效。
     * @param len Classic CAN 数据字节数（0..8），DLC 9..15 按 8 字节处理。
     * @param context 注册时保存的设备实例或用户数据。
     * @note 只分发标准 Classic 数据帧，远程帧不进入设备回调。
     * @note 回调运行在 FDCAN 接收中断中，不应阻塞。
     */
    typedef void (*CAN_RxCallback_t)(FDCAN_HandleTypeDef *hfdcan,
                                     uint32_t id,
                                     uint8_t *data,
                                     uint32_t len,
                                     void *context);

    /**
     * @brief 一帧完整的 Classic CAN 发送数据。
     * @note 队列和周期槽都会复制结构体内容，调用者可以使用局部变量。
     */
    typedef struct
    {
        FDCAN_HandleTypeDef *hfdcan;     /*!< 目标 FDCAN 总线句柄。 */
        uint32_t id;                     /*!< 标准帧 ID，取值范围为 0x000~0x7FF。 */
        uint8_t data[FDCAN_MAX_PAYLOAD]; /*!< 待发送的数据。 */
        uint8_t len;                     /*!< 有效数据长度，取值范围为 1~8。 */
    } Struct_CAN_Tx_Msg;

    /**
     * @brief 初始化三条 FDCAN 总线、插入队列和周期发送槽，清除待重试插入消息。
     * @note 应在 RTOS 内核初始化完成后、创建 CAN 发送任务前调用一次。
     */
    void BSP_CAN_ConfigInit(void);

    void BSP_CAN_Recover(void);

    /** @brief 设置运动帧门控，关闭时立即作废待发运动帧。 */
    void BSP_CAN_SetMotionAllowed(bool allowed);

    /** @brief 作废待发运动帧并请求硬件取消，保留全零停机帧和非运动管理帧。 */
    void BSP_CAN_DiscardPendingSlots(void);

    /** @brief 作废指定总线和 ID 的周期帧和异步运动帧，取消对应的硬件运动帧。 */
    void BSP_CAN_DiscardPendingSlot(FDCAN_HandleTypeDef *hfdcan, uint32_t id);

    /**
     * @brief 注册一个接收回调。
     * @param can_id 要监听的标准帧 ID。
     * @param hfdcan 要监听的 FDCAN 总线句柄。
     * @param callback 收到匹配报文时调用的函数。
     * @param context 回调对应的设备实例或用户数据，BSP 不解析其内容。
     * @return true 注册成功；false 参数无效、注册表已满或相同回调实例已注册。
     * @note 同一 (hfdcan, can_id) 可注册多个不同的 (callback, context)。
     * @note callback 在 FDCAN 接收中断中执行，不应进行阻塞操作。
     */
    bool BSP_CAN_RegisterCallback(uint32_t can_id,
                                  FDCAN_HandleTypeDef *hfdcan,
                                  CAN_RxCallback_t callback,
                                  void *context);

    /**
     * @brief 把一帧消息插入发送队列。
     * @param tx_msg 要插入队列的完整 CAN 消息。
     * @return true 已成功复制到队列，false 表示参数无效、全局中断已关闭或未能入队。
     * @note 本接口不检查运动许可。可能引起运动的命令（包括主动回零）使用 CAN_Tx_SubmitMotion。
     * @note 等待超过 20 ms 或跨越 Bus-Off 恢复的消息作废。
     * @note 函数会复制消息内容，返回后调用者可以继续修改或释放原变量。
     * @note 可在任务或允许调用 RTOS API 的 ISR 内使用，调用时应保持全局中断开启。
     */
    bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg *tx_msg);

    /**
     * @brief 提交有序运动或使能命令，门控关闭时拒绝。
     * @note 每个 (hfdcan, id) 占用一个周期槽，用于追踪单个 ID 的停用代次。
     */
    bool CAN_Tx_SubmitMotion(const Struct_CAN_Tx_Msg *tx_msg);

    /**
     * @brief 更新周期发送缓冲。
     * @param tx_msg 要发布的最新周期消息。
     * @return true 已更新或分配周期槽；false 参数无效、周期槽已满或运动门控关闭。
     * @note BSP 自动按 (hfdcan, id) 查找或分配槽，不需要设备层保存槽号。
     * @note 相同键只保留最新数据；不同总线或不同 ID 使用不同槽。
     * @note 发布超过 CAN_TX_SLOT_MAX_AGE_US 的周期帧将直接作废。
     * @note 更新周期槽后唤醒发送任务。若调用者关闭了全局中断，发送任务通过超时兜底读取周期槽。
     * @note 从 ISR 调用时须满足 RTOS 中断优先级要求。
     */
    bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg *tx_msg);

    /**
     * @brief 发布周期帧，按其计算时间处理总线恢复、全局停机和超时。
     * @param tx_msg 要发布的最新周期消息。
     * @param timestamp_us 计算指令时的 SYS_Timestamp_Get_Microsecond() 读数，控制周期内可传 SYS_Control.Get_Cycle_Start_us()。
     */
    bool CAN_Tx_PerformStamped(const Struct_CAN_Tx_Msg *tx_msg, uint64_t timestamp_us);

    /** @brief 发布协议规定的全零停机帧，门控关闭时仍可发送。 */
    bool CAN_Tx_PerformSafe(const Struct_CAN_Tx_Msg *tx_msg);

    /**
     * @brief 按总线分别处理插入发送队列。
     * @details FIFO 满或 HAL 写入失败时仅暂停对应总线，待发送帧保留至下次重试。
     * @note 只能由同一个 CAN 发送任务调用。
     */
    void BSP_CAN_SendAsync(void);

    /**
     * @brief 周期检查所有发送槽，并发送尚未处理的最新数据。
     * @return true 所有待处理槽均已写入硬件 FIFO 或已作废；
     *         false 至少有一个待处理槽暂时未能写入硬件 FIFO。
     * @note 通常由 CAN 发送任务周期调用。
     */
    bool BSP_CAN_SendPer(void);

#ifdef __cplusplus
}
#endif

#endif
