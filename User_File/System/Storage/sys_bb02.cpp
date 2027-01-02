/**
 * @file    sys_bb02.cpp
 * @author  zzm
 * @brief   小端 BB02 变长波形块编解码（按字节访问，不对变长载荷执行未对齐类型转换）
 */

#include "bb02.h"
#include "sys_fault.h"
#include <string.h>

uint32_t BB02_Width(uint32_t type)
{
    static constexpr uint8_t width[] = {0, 1, 1, 1, 2, 2, 4, 4, 4};
    static_assert(sizeof(width) == BB02_TYPE_FLOAT32 + 1, "BB02 width table");
    return type <= BB02_TYPE_FLOAT32 ? width[type] : 0;
}

static uint32_t Frame_Size(uint16_t mask, uint64_t types)
{
    uint32_t size = 8;
    while (mask)
    {
        if (mask & 1U)
        {
            const uint32_t width = BB02_Width(types & 15U);
            if (!width)
                return 0;
            size += width;
        }
        mask >>= 1;
        types >>= 4;
    }
    return size;
}

uint32_t BB02_Encode(uint8_t *dst, uint32_t run, uint64_t types, const Struct_BB02_Sample *samples, uint32_t count,
                     uint32_t *consumed)
{
    uint32_t offset = 32;
    uint16_t n = 0;
    *consumed = 0;
    if (!count || !run)
        return 0;
    const Struct_BB02_Sample &first = samples[0];
    for (; n < count; ++n)
    {
        const Struct_BB02_Sample &frame = samples[n];
        const uint64_t dt = frame.Timestamp_us - first.Timestamp_us;
        if (n && (frame.Seq == 0 || frame.Seq != first.Seq + n ||
                  frame.Timestamp_us <= samples[n - 1].Timestamp_us || dt >= 40000))
            break;
        const uint32_t bytes = Frame_Size(frame.Channel_Mask, types);
        if (!bytes || (frame.Flags & ~15U))
            return 0;
        if (offset + bytes + 4 > BB02_BLOCK_LIMIT)
            break;
        const uint32_t delta = (uint32_t) dt;
        memcpy(dst + offset, &delta, 4);
        memcpy(dst + offset + 4, &frame.Channel_Mask, 2);
        memcpy(dst + offset + 6, &frame.Flags, 2);
        offset += 8;
        for (unsigned i = 0; i < BB02_CHANNEL_COUNT; ++i)
        {
            if (!(frame.Channel_Mask & (1U << i)))
                continue;
            const unsigned width = BB02_Width((types >> (4 * i)) & 15);
            memcpy(dst + offset, &frame.Raw_Data[i], width);
            offset += width;
        }
    }
    const uint16_t length = offset + 4;
    memcpy(dst, "BB02", 4);
    memcpy(dst + 4, &length, 2);
    memcpy(dst + 6, &n, 2);
    memcpy(dst + 8, &run, 4);
    memcpy(dst + 12, &first.Seq, 4);
    memcpy(dst + 16, &first.Timestamp_us, 8);
    memcpy(dst + 24, &types, 8);
    const uint32_t crc = Sys_Fault_Compute_CRC32(dst, offset);
    memcpy(dst + offset, &crc, 4);
    *consumed = n;
    return length;
}

bool BB02_Decode(const uint8_t *src, uint32_t length, Struct_BB02_Block *info)
{
    if (!src || !info || length < 44 || length > BB02_BLOCK_LIMIT || memcmp(src, "BB02", 4))
        return false;
    uint16_t bytes, count;
    uint32_t crc;
    memcpy(&bytes, src + 4, 2);
    memcpy(&count, src + 6, 2);
    memcpy(&crc, src + length - 4, 4);
    if (length != bytes || !count || count > (length - 36) / 8 || crc != Sys_Fault_Compute_CRC32(src, length - 4))
        return false;
    Struct_BB02_Block b = {};
    b.Count = count;
    memcpy(&b.Run_Id, src + 8, 4);
    memcpy(&b.First_Seq, src + 12, 4);
    memcpy(&b.First_us, src + 16, 8);
    memcpy(&b.Types, src + 24, 8);
    if (!b.Run_Id || b.First_Seq > UINT32_MAX - (count - 1U))
        return false;
    for (unsigned i = 0; i < BB02_CHANNEL_COUNT; ++i)
        if (((b.Types >> (4 * i)) & 15U) > BB02_TYPE_FLOAT32)
            return false;
    unsigned pos = 32;
    for (unsigned n = 0; n < count; ++n)
    {
        if (pos + 8 > length - 4)
            return false;
        uint32_t delta;
        uint16_t mask, flags;
        memcpy(&delta, src + pos, 4);
        memcpy(&mask, src + pos + 4, 2);
        memcpy(&flags, src + pos + 6, 2);
        const unsigned size = Frame_Size(mask, b.Types);
        if (!size || (flags & ~15U) || pos + size > length - 4 || delta > UINT64_MAX - b.First_us ||
            (n ? b.First_us + delta <= b.Last_us : delta != 0))
            return false;
        b.Last_us = b.First_us + delta;
        pos += 8;
        for (unsigned i = 0; i < BB02_CHANNEL_COUNT; ++i)
        {
            if (!(mask & (1U << i)))
                continue;
            const uint32_t type = (b.Types >> (4 * i)) & 15;
            if (type == BB02_TYPE_BOOL && src[pos] > 1)
                return false;
            pos += BB02_Width(type);
        }
    }
    if (pos != length - 4)
        return false;
    *info = b;
    return true;
}
