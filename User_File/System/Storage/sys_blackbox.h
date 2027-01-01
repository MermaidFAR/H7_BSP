/**
 * @file    sys_blackbox.h
 * @author  zzm
 * @brief   单生产者、单消费者飞行记录
 */

#ifndef SYS_BLACKBOX_H
#define SYS_BLACKBOX_H

#include <stdint.h>

#define SYS_BLACKBOX_MAGIC 0x42423031U
#define SYS_BLACKBOX_CAPACITY 512U

enum Enum_Sys_Blackbox_Flag
{
    SYS_BLACKBOX_SAFE = 1U,
    SYS_BLACKBOX_SYSID_ACTIVE = 2U,
    SYS_BLACKBOX_POLICY_ACTIVE = 4U,
    SYS_BLACKBOX_CRASH_ANCHOR = 8U
};

struct Struct_Sys_Blackbox_Frame
{
    uint32_t Magic;
    uint32_t Seq;
    uint64_t Timestamp_us;
    uint16_t Flags;
    uint16_t Channel_Mask;
    float Values[11];
};
static_assert(sizeof(Struct_Sys_Blackbox_Frame) == 64U, "BB01 wire layout");

struct Struct_Sys_Blackbox_Stats
{
    uint32_t Pushed_Count;
    uint32_t Flushed_Count;
    uint32_t Dropped_Count;
    uint32_t Ring_High_Water;
    uint32_t TSDB_Used_Bytes;
    bool Frozen;
    bool Enabled;
};

/** @brief ControlTask 填入采样时间、标志、掩码和值。入队时自动写 Magic 和 Seq。 */
bool Sys_Blackbox_Push(const Struct_Sys_Blackbox_Frame *frame);
void Sys_Blackbox_Set_Enabled(bool enabled);
void Sys_Blackbox_Set_Frozen(bool frozen);
bool Sys_Blackbox_Is_Frozen(void);
bool Sys_Blackbox_Clear(void);
void Sys_Blackbox_Get_Stats(Struct_Sys_Blackbox_Stats *out);

#endif /* SYS_BLACKBOX_H */
