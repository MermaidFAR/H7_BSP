#ifndef AUDIT_DEVICES_POWER_H
#define AUDIT_DEVICES_POWER_H

#include <stdint.h>

struct Audit_Power
{
    bool Is_Initialized() const { return false; }
    bool Get_Power_Voltage(float *voltage, uint64_t *timestamp) const
    {
        *voltage = 0.0f;
        *timestamp = 0;
        return false;
    }
};
inline Audit_Power BSP_Power;

#endif
