/** @file channel_writer.c @author zzm @brief Exercise the device-side C publishing API. */
#include "sys_blackbox.h"

bool Device_Publish(float value)
{
    return Sys_Blackbox_Set_Value(10, value);
}
