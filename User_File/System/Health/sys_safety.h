/**
 * @file    sys_safety.h
 * @author  zzm
 * @brief   运动许可与导出停机联锁
 */

#ifndef SYS_SAFETY_H
#define SYS_SAFETY_H

bool Sys_Safety_Is_Exporting(void);
bool Sys_Safety_Is_Safe(void);

/** @brief 仅由控制任务在每拍开始时更新 CAN 门控，返回本拍许可。 */
bool Sys_Safety_Update_Motion(void);

/** @brief 调度前锁存按键停机请求，此时 CAN 尚未初始化。 */
void Sys_Safety_Latch_Boot_Export(void);

/** @brief 存储任务进入导出时立即停机，退出后由下一控制拍重新判定许可。 */
void Sys_Safety_Set_Export(bool enable);

#endif /* SYS_SAFETY_H */
