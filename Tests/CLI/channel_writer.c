/** @file channel_writer.c @author zzm @brief Exercise the device-side C publishing API. */
#include "sys_blackbox.h"
#include "sys_event.h"

bool Device_Publish(float value)
{
    return Sys_Blackbox_Set_Value(10, value);
}

bool Device_Record(uint32_t code, uint32_t argument)
{
    return Sys_Event_Record(code, argument);
}
