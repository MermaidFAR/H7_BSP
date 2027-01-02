/**
 * @file    bb02.h
 * @author  zzm
 * @brief   BB02 采集队列、运行目录与内部存储协议
 */

#ifndef BB02_H
#define BB02_H

#include "sys_recording.h"
#include <stdint.h>

constexpr unsigned BB02_CHANNEL_COUNT = 16;
constexpr unsigned BB02_BLOCK_LIMIT = 1920;

/** @brief 运行目录中的单通道描述（32 B，Flags 低两位为已配置与跟随全局频率）。 */
struct Struct_BB02_Channel
{
    uint16_t Rate_Hz;
    uint8_t Type, Flags;
    float Scale;
    char Name[16], Unit[8];
};

/** @brief 采样环形队列中的单拍原始样本（80 B）。 */
struct Struct_BB02_Sample
{
    uint64_t Timestamp_us;
    uint32_t Seq;
    uint16_t Flags, Channel_Mask;
    uint32_t Raw_Data[BB02_CHANNEL_COUNT];
};

/** @brief A/B 运行目录记录（RUN2，532 B，含 16 路通道元数据与末尾 CRC32）。 */
struct Struct_Run_Meta
{
    uint32_t Magic, Run_Id, Bank, Rate;
    Struct_BB02_Channel Channel[BB02_CHANNEL_COUNT];
    uint32_t Crc32;
};
static_assert(sizeof(Struct_BB02_Sample) == 80 && sizeof(Struct_Run_Meta) == 532, "BB02 layout");

/** @brief 已校验 BB02 数据块的元信息摘要。 */
struct Struct_BB02_Block
{
    uint64_t First_us, Last_us, Types;
    uint32_t Run_Id, First_Seq, Count;
};

/* BB02 编解码与采集队列内部接口 */
uint32_t BB02_Encode(uint8_t *dst, uint32_t run_id, uint64_t types, const Struct_BB02_Sample *samples,
                     uint32_t count, uint32_t *consumed);
bool BB02_Decode(const uint8_t *src, uint32_t length, Struct_BB02_Block *info);
bool Blackbox_Push_Sample(const Struct_BB02_Sample &sample);
void Blackbox_Begin_Capture(Struct_Run_Meta &meta);
void Blackbox_End_Capture();
bool Blackbox_Start_Locked(const Struct_Run_Meta &meta);
bool Blackbox_Pending_Through(uint64_t until);
uint32_t BB02_Width(uint32_t type);

/* 独立故障快照与运行目录内部接口（Locked 函数要求持有存储总线） */
bool Snapshot_Mount_Locked();
bool Snapshot_Service_Locked();
void Snapshot_Append_Block(uint32_t addr, uint32_t length, uint64_t first, uint64_t last);
void Snapshot_Reset_History();
bool Snapshot_Is_Busy();
bool Snapshot_Force_Flush(uint64_t first, uint64_t now);
uint32_t Snapshot_Dropped();
const Struct_Run_Meta &Recording_Meta();
bool Recording_Service_Locked();
bool Recording_Mount_Locked();
void Recording_Fail();
void Recording_Reset_Error();

#endif /* BB02_H */
