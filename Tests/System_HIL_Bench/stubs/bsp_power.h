#ifndef HIL_BSP_POWER_H
#define HIL_BSP_POWER_H

#include <cstdint>

struct Hil_Power
{
    bool Is_Initialized() const { return true; }
    bool Get_Power_Voltage(float *voltage, uint64_t *timestamp) const;
};
inline Hil_Power BSP_Power;
#endif
