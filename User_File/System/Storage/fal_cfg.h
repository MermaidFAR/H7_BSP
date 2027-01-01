/**
 * @file    fal_cfg.h
 * @author  zzm
 * @brief   末尾 64 KiB 保留
 */

#ifndef FAL_CFG_H
#define FAL_CFG_H
#define FAL_PRINTF(...) ((void) 0)
#define FAL_PART_HAS_TABLE_CFG
#define FAL_NOR_SIZE (8U * 1024U * 1024U)
#define FAL_SECTOR_SIZE 4096U
extern const struct fal_flash_dev Fal_W25Q64JV;
#define FAL_FLASH_DEV_TABLE {&Fal_W25Q64JV}
#define FAL_PART_TABLE                                                            \
    {                                                                             \
        {FAL_PART_MAGIC_WORD, "kv_param", "w25q64jv", 0x000000, 128U * 1024U, 0}, \
        {FAL_PART_MAGIC_WORD, "crash_log", "w25q64jv", 0x020000, 64U * 1024U, 0}, \
        {FAL_PART_MAGIC_WORD, "blackbox_tsdb", "w25q64jv", 0x030000, 7936U * 1024U, 0}}

#endif /* FAL_CFG_H */
