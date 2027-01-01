/**
 * @file    fdb_cfg.h
 * @author  zzm
 * @brief   W25Q64JV NOR 配置
 */

#ifndef FDB_CFG_H
#define FDB_CFG_H
#define FDB_USING_KVDB
#define FDB_USING_TSDB
#define FDB_USING_FAL_MODE
#define FDB_WRITE_GRAN 1
#define FDB_USING_TIMESTAMP_64BIT
#define FDB_USING_READ_CACHE 0
#define FDB_PRINT(...) ((void) 0)

#endif /* FDB_CFG_H */
