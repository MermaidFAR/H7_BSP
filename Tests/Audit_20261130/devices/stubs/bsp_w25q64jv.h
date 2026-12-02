#ifndef AUDIT_DEVICES_FLASH_H
#define AUDIT_DEVICES_FLASH_H

struct Audit_Flash
{
    bool Is_Initialized() const { return false; }
};
inline Audit_Flash BSP_W25Q64JV;

#endif
