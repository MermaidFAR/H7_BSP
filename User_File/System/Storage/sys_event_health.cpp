/**
 * @file    sys_event_health.cpp
 * @author  zzm
 * @brief   把健康快照的异常、恢复和健康许可边沿转换为事件
 */

#include "sys_event.h"
#include "storage_internal.h"
#include "sys_health.h"
#if defined(__ARM_ARCH_7EM__)
#include "fdcan.h"
#include "spi.h"
#include "usart.h"
#endif

struct Event_State
{
    uint32_t Reason;
    Enum_Sys_Health_State State;
};

struct Event_Device
{
    const char *Name;
    const void *Bus;
    uint32_t Id;
    Enum_Sys_Health_Device_Type Type;
    Event_State Health;
};

static Event_State IMU, Power, Flash;
static STORAGE_D1 Event_Device Devices[2][SYS_HEALTH_MAX_DEVICES];
static unsigned Bank;
static uint32_t Device_Count;
static bool Was_Allowed, Stopped;

const char *Sys_Event_Bus_Name(const void *bus)
{
#if defined(__ARM_ARCH_7EM__)
    static const struct
    {
        const void *Handle;
        const char *Name;
    } buses[] = {
        {&hfdcan1, "CAN1"}, {&hfdcan2, "CAN2"}, {&hfdcan3, "CAN3"},
        {&huart1, "UART1"}, {&huart2, "UART2"}, {&huart3, "UART3"},
        {&huart4, "UART4"}, {&huart5, "UART5"}, {&huart6, "UART6"},
        {&huart7, "UART7"}, {&huart8, "UART8"}, {&huart9, "UART9"},
        {&huart10, "UART10"}, {&hspi2, "SPI2"}, {&hspi6, "SPI6"},
    };
    for (size_t i = 0; i < sizeof(buses) / sizeof(buses[0]); ++i)
    {
        if (buses[i].Handle == bus)
        {
            return buses[i].Name;
        }
    }
#endif
    return bus == nullptr ? "-" : "other";
}

static void Label(char *dest, size_t capacity, const char *text)
{
    for (size_t i = 0; text != nullptr && i + 1U < capacity && text[i]; ++i)
    {
        dest[i] = text[i] >= ' ' && text[i] <= '~' ? text[i] : '?';
    }
}

static void Observe(Event_State &previous, const volatile Struct_Sys_Health_Item &now,
                    const volatile Struct_Sys_Health &health, const char *name,
                    const volatile Struct_Sys_Health_Device *device = nullptr)
{
    // 滞回阶段的 RECOVERING 位不产生第二次故障，恢复以实际回到 OK 为准。
    const Event_State next = {now.Reason & ~(uint32_t) HEALTH_REASON_RECOVERING, now.State};
    const Event_State old = previous;
    previous = next;
    if ((next.State == old.State && next.Reason == old.Reason) ||
        (next.State < HEALTH_WARN && old.State < HEALTH_WARN))
    {
        return;
    }
    Struct_Sys_Event event = {};
    event.Kind = SYS_EVENT_BOARD;
    event.Timestamp_us = health.Updated_At_us;
    event.Previous = (uint8_t) old.State;
    event.Current = (uint8_t) next.State;
    event.Code = next.State == HEALTH_OK ? old.Reason : next.Reason;
    event.Argument = now.Data_Age_ms;
    event.Voltage_V = health.Power_Voltage_V;
    Label(event.Name, sizeof(event.Name), name);
    if (device != nullptr)
    {
        event.Kind = device->Optional ? SYS_EVENT_OPTIONAL : SYS_EVENT_DEVICE;
        event.Type = (uint8_t) device->Type;
        event.Id = device->Id;
        Label(event.Bus, sizeof(event.Bus), Sys_Event_Bus_Name(device->Bus));
    }
    Event_Enqueue(event);
}

void Sys_Event_Observe_Health(const volatile Struct_Sys_Health &health)
{
    Recording_Observe_Power(health.Updated_At_us, health.Power.State == HEALTH_OK &&
                            health.Power_Voltage_V >= SYS_HEALTH_MIN_POWER_V);
    const bool allowed = health.Safe_To_Run != 0U;
    if (Was_Allowed && !allowed)
    {
        Snapshot_Trigger_Health(health.Updated_At_us);
    }
    Observe(Power, health.Power, health, "Power");
    Observe(IMU, health.IMU, health, "BMI088");
    Observe(Flash, health.Flash, health, "Flash");

    // 两份固定表按身份匹配，快照重新排序或压紧时保留原设备的历史。
    Event_Device *current = Devices[Bank ^ 1U];
    const uint32_t count = health.Device_Count <= SYS_HEALTH_MAX_DEVICES ? health.Device_Count : SYS_HEALTH_MAX_DEVICES;
    for (uint32_t i = 0; i < count; ++i)
    {
        const volatile Struct_Sys_Health_Device &device = health.Device[i];
        Event_Device &item = current[i];
        item = {device.Name, device.Bus, device.Id, device.Type, {}};
        for (uint32_t j = 0; j < Device_Count; ++j)
        {
            Event_Device &old = Devices[Bank][j];
            if (old.Health.State != HEALTH_DISABLED && old.Name == item.Name &&
                old.Bus == item.Bus && old.Id == item.Id && old.Type == item.Type)
            {
                item.Health = old.Health;
                old.Health.State = HEALTH_DISABLED;
                break;
            }
        }
        Observe(item.Health, device.Health, health, item.Name, &device);
    }
    Device_Count = count;
    Bank ^= 1U;

    // 正常上电首次放行不占用事件槽。只有健康许可撤销和其后的恢复需要记录。
    if ((Was_Allowed && !allowed) || (Stopped && allowed))
    {
        Struct_Sys_Event event = {};
        event.Kind = SYS_EVENT_PERMISSION;
        event.Timestamp_us = health.Updated_At_us;
        event.Previous = Was_Allowed;
        event.Current = allowed;
        event.Voltage_V = health.Power_Voltage_V;
        Event_Enqueue(event);
        Stopped = !allowed;
    }
    Was_Allowed = allowed;
}
