/**
 * @file    fal_w25q64jv_port.cpp
 * @author  zzm
 * @brief   FAL 只负责边界和扇区拆分，传输由 BSP 管理
 */

#include "bsp_w25q64jv.h"
#include "storage_internal.h"
#include <string.h>

// 上游部分扫描和格式化路径不传递 I/O 错误。首次失败后禁止本次操作继续擦写。
static bool IO_Error;

bool Storage_Flash_Ready(void)
{
    return BSP_W25Q64JV.Is_Initialized();
}

void Storage_Reset_IO(void)
{
    IO_Error = false;
}

bool Storage_IO_Ok(void)
{
    return !IO_Error;
}

static bool Valid_Range(long offset, size_t size)
{
    return !IO_Error && offset >= 0 && (size_t) offset < FAL_NOR_SIZE &&
           size <= FAL_NOR_SIZE - (size_t) offset;
}

static int Read(long offset, uint8_t *buf, size_t size)
{
    if (buf == nullptr || !Valid_Range(offset, size) ||
        !BSP_W25Q64JV.Read_Data(buf, (uint32_t) offset, (uint32_t) size))
    {
        IO_Error = true;
        if (buf != nullptr && size <= FAL_SECTOR_SIZE)
        {
            memset(buf, 0xff, size);
        }
        return -1;
    }
    return (int) size;
}

static int Write(long offset, const uint8_t *buf, size_t size)
{
    if (buf == nullptr || !Valid_Range(offset, size) ||
        !BSP_W25Q64JV.Write_Data(buf, (uint32_t) offset, (uint32_t) size))
    {
        IO_Error = true;
        return -1;
    }
    return (int) size;
}

// 仅允许在独占锁下对逐字节验证为空白的整区跳过首次重复擦除。
static bool Already_Blank;
void Storage_Skip_Blank_Erase(bool enable) { Already_Blank = enable; }

static int Erase(long offset, size_t size)
{
    if (!Valid_Range(offset, size) || offset % FAL_SECTOR_SIZE != 0 || size % FAL_SECTOR_SIZE != 0U)
    {
        return -1;
    }
    for (size_t i = 0; i < size; i += FAL_SECTOR_SIZE)
    {
        if (!Already_Blank && !BSP_W25Q64JV.Erase_Sector((uint32_t) offset + (uint32_t) i))
        {
            IO_Error = true;
            return -1;
        }
    }
    return (int) size;
}

const struct fal_flash_dev Fal_W25Q64JV = {
    "w25q64jv", 0U, FAL_NOR_SIZE, FAL_SECTOR_SIZE, {nullptr, Read, Write, Erase}, 1U};
