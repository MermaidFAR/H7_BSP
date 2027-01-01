/**
 * @file    sys_param.cpp
 * @author  zzm
 * @brief   描述符注册、KVDB 校验和文本导出
 */

#include "sys_param.h"
#include "storage_internal.h"
#include "sys_critical.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static STORAGE_D1 struct fdb_kvdb KV;
static STORAGE_D1 Struct_Sys_Param_Desc Table[SYS_PARAM_MAX_COUNT];
static STORAGE_D1 char Keys[SYS_PARAM_MAX_COUNT][32];
static STORAGE_D1 uint8_t Defaults[4096];
static STORAGE_D1 uint8_t Scratch[SYS_PARAM_MAX_SIZE];
static uint16_t Count;
static size_t Defaults_Used;

static const Struct_Sys_Param_Desc *Find(const char *key)
{
    for (uint16_t i = 0; key != nullptr && i < Count; i++)
    {
        if (strcmp(Table[i].Key, key) == 0)
        {
            return &Table[i];
        }
    }
    return nullptr;
}

// 用 double 比较，避免 int32 边界在转成 float 时丢失低位。
static double Number(Enum_Sys_Param_Type type, const void *data)
{
    float f;
    int32_t i;
    uint32_t u;
    if (type == SYS_PARAM_TYPE_FLOAT)
    {
        memcpy(&f, data, sizeof(f));
        return (double) f;
    }
    if (type == SYS_PARAM_TYPE_INT32)
    {
        memcpy(&i, data, sizeof(i));
        return (double) i;
    }
    memcpy(&u, data, sizeof(u));
    return (double) u;
}

static bool Valid(const Struct_Sys_Param_Desc &desc, const void *data)
{
    if (desc.Type == SYS_PARAM_TYPE_BLOB)
    {
        return true;
    }
    const double value = Number(desc.Type, data);
    return isfinite(value) && value >= (double) desc.Min_Value && value <= (double) desc.Max_Value;
}

bool Sys_Param_Register(const Struct_Sys_Param_Desc *descs, uint16_t count)
{
    if (descs == nullptr || count == 0U || count > SYS_PARAM_MAX_COUNT - Count)
    {
        return false;
    }
    size_t used = Defaults_Used;
    for (uint16_t i = 0; i < count; i++)
    {
        const Struct_Sys_Param_Desc &d = descs[i];
        if (d.Key == nullptr || d.Key[0] == '\0' || strlen(d.Key) >= sizeof(Keys[0]) ||
            strpbrk(d.Key, "\r\n=") != nullptr || Find(d.Key) != nullptr ||
            d.Value_Ptr == nullptr || d.Size == 0U || d.Size > SYS_PARAM_MAX_SIZE ||
            (unsigned) d.Type > SYS_PARAM_TYPE_BLOB ||
            (d.Type != SYS_PARAM_TYPE_BLOB && (d.Size != 4U || !isfinite(d.Min_Value) || !isfinite(d.Max_Value))))
        {
            return false;
        }
        for (uint16_t j = 0; j < i; j++)
        {
            if (strcmp(descs[j].Key, d.Key) == 0)
            {
                return false;
            }
        }
        const uint16_t index = Count + i;
        Table[index] = d;
        strcpy(Keys[index], d.Key);
        Table[index].Key = Keys[index];
        if (d.Default_Ptr == nullptr)
        {
            if (used + d.Size > sizeof(Defaults))
            {
                return false;
            }
            memcpy(Defaults + used, d.Value_Ptr, d.Size);
            Table[index].Default_Ptr = Defaults + used;
            used += d.Size;
        }
        if (!Valid(d, Table[index].Default_Ptr))
        {
            return false;
        }
    }
    Defaults_Used = used;
    Count += count;
    return true;
}

uint16_t Sys_Param_Get_Count(void)
{
    return Count;
}

const Struct_Sys_Param_Desc *Sys_Param_Get_Desc(uint16_t index)
{
    return index < Count ? &Table[index] : nullptr;
}

// CLI 和存储任务可同时访问标量。临界区仅覆盖 4 字节复制，BLOB 由应用单独协调。
static void Copy_Value(void *dst, const void *src, uint16_t size)
{
    if (size == 4U)
    {
        const uint32_t mask = SYS_Enter_Critical();
        memcpy(dst, src, 4U);
        SYS_Exit_Critical(mask);
    }
    else
    {
        memcpy(dst, src, size);
    }
}

static bool Read_Number(const Struct_Sys_Param_Desc &d, double *value)
{
    uint32_t bits;
    if (d.Type == SYS_PARAM_TYPE_BLOB)
    {
        return false;
    }
    Copy_Value(&bits, d.Value_Ptr, 4U);
    *value = Number(d.Type, &bits);
    return Valid(d, &bits);
}

static bool Load_Locked(void)
{
    for (uint16_t i = 0; i < Count; i++)
    {
        const Struct_Sys_Param_Desc &d = Table[i];
        struct fdb_blob blob = {};
        const size_t length = fdb_kv_get_blob(&KV, d.Key, fdb_blob_make(&blob, Scratch, d.Size));
        if (!Storage_IO_Ok())
        {
            return false;
        }
        const bool valid = length == d.Size && blob.saved.len == d.Size && Valid(d, Scratch);
        Copy_Value(d.Value_Ptr, valid ? Scratch : d.Default_Ptr, d.Size);
    }
    return true;
}

bool Param_Mount_Locked(void)
{
    memset(&KV, 0, sizeof(KV));
    return fdb_kvdb_init(&KV, "params", "kv_param", nullptr, nullptr) == FDB_NO_ERR &&
           Storage_IO_Ok() && Load_Locked();
}

bool Sys_Param_Load_All(void)
{
    if (!Storage_Try_Lock())
    {
        return false;
    }
    const bool ok = Load_Locked();
    Storage_Unlock();
    return ok;
}

static bool Save_One(const Struct_Sys_Param_Desc &d)
{
    struct fdb_blob blob;
    Copy_Value(Scratch, d.Value_Ptr, d.Size);
    return Valid(d, Scratch) &&
           fdb_kv_set_blob(&KV, d.Key, fdb_blob_make(&blob, Scratch, d.Size)) == FDB_NO_ERR && Storage_IO_Ok();
}

bool Param_Save_Locked(const char *key)
{
    if (key != nullptr)
    {
        const Struct_Sys_Param_Desc *d = Find(key);
        return d != nullptr && Save_One(*d);
    }
    for (uint16_t i = 0; i < Count; i++)
    {
        if (!Save_One(Table[i]))
        {
            return false;
        }
    }
    return true;
}

bool Sys_Param_Save_Key(const char *key)
{
    if (key == nullptr || !Storage_Try_Lock())
    {
        return false;
    }
    const bool ok = Param_Save_Locked(key);
    Storage_Unlock();
    return ok;
}

bool Sys_Param_Save_All(void)
{
    if (!Storage_Try_Lock())
    {
        return false;
    }
    const bool ok = Param_Save_Locked(nullptr);
    Storage_Unlock();
    return ok;
}

bool Param_Reset_Locked(void)
{
    for (uint16_t i = 0; i < Count; i++)
    {
        Copy_Value(Table[i].Value_Ptr, Table[i].Default_Ptr, Table[i].Size);
    }
    return Param_Save_Locked(nullptr);
}

bool Sys_Param_Reset_Defaults(void)
{
    if (!Storage_Try_Lock())
    {
        return false;
    }
    const bool ok = Param_Reset_Locked();
    Storage_Unlock();
    return ok;
}

bool Sys_Param_Set_By_Name(const char *key, float value)
{
    const Struct_Sys_Param_Desc *d = Find(key);
    if (d == nullptr || d->Type == SYS_PARAM_TYPE_BLOB || !isfinite(value) ||
        value < d->Min_Value || value > d->Max_Value)
    {
        return false;
    }
    if (d->Type == SYS_PARAM_TYPE_FLOAT)
    {
        Copy_Value(d->Value_Ptr, &value, sizeof(value));
    }
    else if (truncf(value) != value)
    {
        return false;
    }
    else if (d->Type == SYS_PARAM_TYPE_INT32 && value >= -2147483648.0f && value < 2147483648.0f)
    {
        const int32_t i = (int32_t) value;
        Copy_Value(d->Value_Ptr, &i, sizeof(i));
    }
    else if (d->Type == SYS_PARAM_TYPE_UINT32 && value >= 0.0f && value < 4294967296.0f)
    {
        const uint32_t u = (uint32_t) value;
        Copy_Value(d->Value_Ptr, &u, sizeof(u));
    }
    else
    {
        return false;
    }
    return true;
}

bool Sys_Param_Get_By_Name(const char *key, float *out)
{
    const Struct_Sys_Param_Desc *d = Find(key);
    double value;
    if (d == nullptr || out == nullptr || !Read_Number(*d, &value))
    {
        return false;
    }
    *out = (float) value;
    return true;
}

// nano.specs 默认不提供 %f。用整数格式输出九位有效数字，避免引入浮点 printf 和堆分配。
void Sys_Param_Format_Number(char *text, size_t size, double value)
{
    if (!isfinite(value))
    {
        snprintf(text, size, "invalid");
        return;
    }
    const char *sign = value < 0.0 ? "-" : "";
    double magnitude = fabs(value);
    if (magnitude <= (double) UINT32_MAX && magnitude == (double) (uint32_t) magnitude)
    {
        snprintf(text, size, "%s%lu", sign, (unsigned long) magnitude);
        return;
    }
    int exponent = 0;
    while (magnitude >= 10.0)
    {
        magnitude /= 10.0;
        exponent++;
    }
    while (magnitude < 1.0)
    {
        magnitude *= 10.0;
        exponent--;
    }
    uint32_t digits = (uint32_t) (magnitude * 100000000.0 + 0.5);
    if (digits == 1000000000U)
    {
        digits /= 10U;
        exponent++;
    }
    char decimal[11];
    snprintf(decimal, sizeof(decimal), "%09lu", (unsigned long) digits);
    size_t end = 9U;
    while (end > 1U && decimal[end - 1U] == '0')
    {
        decimal[--end] = '\0';
    }
    if (exponent >= 0 && exponent < (int) end - 1)
    {
        snprintf(text, size, "%s%.*s.%s", sign, exponent + 1, decimal, decimal + exponent + 1);
    }
    else if (exponent < 0 && exponent >= -4)
    {
        snprintf(text, size, "%s0.%s%s", sign, "000" + (4 + exponent), decimal);
    }
    else
    {
        snprintf(text, size, "%s%c%s%se%d", sign, decimal[0], end > 1U ? "." : "", decimal + 1, exponent);
    }
}

size_t Sys_Param_Format_All(char *buf, size_t buf_size)
{
    if (buf == nullptr || buf_size == 0U)
    {
        return 0U;
    }
    size_t used = 0;
    buf[0] = '\0';
    for (uint16_t i = 0; i < Count; i++)
    {
        const Struct_Sys_Param_Desc &d = Table[i];
        double value;
        char text[32] = "invalid";
        if (d.Type == SYS_PARAM_TYPE_BLOB)
        {
            snprintf(text, sizeof(text), "<blob %u bytes>", (unsigned) d.Size);
        }
        else if (Read_Number(d, &value))
        {
            Sys_Param_Format_Number(text, sizeof(text), value);
        }
        const int n = snprintf(buf + used, buf_size - used, "%s=%s\r\n", d.Key, text);
        if (n < 0 || (size_t) n >= buf_size - used)
        {
            buf[used] = '\0';
            break;
        }
        used += (size_t) n;
    }
    return used;
}
