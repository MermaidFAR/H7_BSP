/**
 * @file    fal_cfg.h
 * @author  zzm
 * @brief   W25Q64JV 8 MiB 片外 NOR 分区表（所有地址均为片外偏移，参数与崩溃区原址保留）
 */

#ifndef FAL_CFG_H
#define FAL_CFG_H

#define FAL_PRINTF(...) ((void) 0)
#define FAL_PART_HAS_TABLE_CFG
#define FAL_NOR_SIZE (8U * 1024U * 1024U)
#define FAL_SECTOR_SIZE 4096U
#define FAL_WAVE_BYTES (3328U * 1024U)
#define FAL_SNAPSHOT_BYTES (1024U * 1024U)
#define FAL_EVENT_BYTES (304U * 1024U)
#define FAL_META_BYTES (8U * 1024U)
#define FAL_STARTUP_BYTES (8U * 1024U)
#define FAL_LOG_START 0x030000U
extern const struct fal_flash_dev Fal_W25Q64JV;
#define FAL_FLASH_DEV_TABLE {&Fal_W25Q64JV}
#define FAL_PART_TABLE                                                             \
    {                                                                              \
        {FAL_PART_MAGIC_WORD, "kv_param", "w25q64jv", 0x000000, 128U * 1024U, 0},  \
        {FAL_PART_MAGIC_WORD, "crash_log", "w25q64jv", 0x020000, 64U * 1024U, 0},  \
        {FAL_PART_MAGIC_WORD, "wave_a", "w25q64jv", FAL_LOG_START, FAL_WAVE_BYTES, 0}, \
        {FAL_PART_MAGIC_WORD, "wave_b", "w25q64jv", 0x370000, FAL_WAVE_BYTES, 0},   \
        {FAL_PART_MAGIC_WORD, "snapshot", "w25q64jv", 0x6b0000, FAL_SNAPSHOT_BYTES, 0}, \
        {FAL_PART_MAGIC_WORD, "event_log", "w25q64jv", 0x7b0000, FAL_EVENT_BYTES, 0}, \
        {FAL_PART_MAGIC_WORD, "run_meta", "w25q64jv", 0x7fc000, FAL_META_BYTES, 0}, \
        {FAL_PART_MAGIC_WORD, "startup_log", "w25q64jv", 0x7fe000, FAL_STARTUP_BYTES, 0}}

#endif /* FAL_CFG_H */
