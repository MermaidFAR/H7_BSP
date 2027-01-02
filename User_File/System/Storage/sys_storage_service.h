/**
 * @file    sys_storage_service.h
 * @author  zzm
 * @brief   存储任务的板载参数、挂载和后台服务
 */

#ifndef SYS_STORAGE_SERVICE_H
#define SYS_STORAGE_SERVICE_H

/** @brief 等待板载 Flash 初始化并注册默认参数。 */
bool Sys_Storage_Prepare_Board(void);
bool Sys_Storage_Mount(void);
/** @brief 处理导出和异步写入。返回 true 时直接进入下一轮。 */
bool Sys_Storage_Run_Background(void);

#endif /* SYS_STORAGE_SERVICE_H */
