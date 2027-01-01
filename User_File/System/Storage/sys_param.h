/**
 * @file    sys_param.h
 * @author  zzm
 * @brief   零堆参数表
 */

#ifndef SYS_PARAM_H
#define SYS_PARAM_H

#include <stddef.h>
#include <stdint.h>

#define SYS_PARAM_MAX_COUNT 64U
#define SYS_PARAM_MAX_SIZE 1024U

enum Enum_Sys_Param_Type
{
    SYS_PARAM_TYPE_FLOAT = 0,
    SYS_PARAM_TYPE_INT32,
    SYS_PARAM_TYPE_UINT32,
    SYS_PARAM_TYPE_BLOB
};

struct Struct_Sys_Param_Desc
{
    const char *Key;
    Enum_Sys_Param_Type Type;
    void *Value_Ptr;
    uint16_t Size;
    float Min_Value;
    float Max_Value;
    const void *Default_Ptr;
};

/** @brief 启动时注册参数表；数值与显式默认值指针须长期有效，未给默认值时快照当前初值（共用 4 KiB）。 */
bool Sys_Param_Register(const Struct_Sys_Param_Desc *descs, uint16_t count);

/** @brief 同步 KVDB 持久化接口（仅限任务上下文；CLI 请经 Sys_Storage_Request 异步提交）。 */
bool Sys_Param_Load_All(void);
bool Sys_Param_Save_All(void);
bool Sys_Param_Save_Key(const char *key);
bool Sys_Param_Reset_Defaults(void);

bool Sys_Param_Set_By_Name(const char *key, float value);
bool Sys_Param_Get_By_Name(const char *key, float *out);
uint16_t Sys_Param_Get_Count(void);
const Struct_Sys_Param_Desc *Sys_Param_Get_Desc(uint16_t index);
void Sys_Param_Format_Number(char *text, size_t size, double value);
size_t Sys_Param_Format_All(char *buf, size_t buf_size);

#endif /* SYS_PARAM_H */
