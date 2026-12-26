#pragma once
#include <stdint.h>
struct Class_NOR
{
    bool Online = true;
    bool Is_Initialized() const
    {
        return Online;
    }
    bool Read_Data(void *dst, uint32_t address, uint32_t size);
    bool Write_Data(const void *src, uint32_t address, uint32_t size);
    bool Erase_Sector(uint32_t address);
};
extern Class_NOR BSP_W25Q64JV;
