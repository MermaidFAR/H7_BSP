#include "stm32h7xx.h"
#include <cassert>
inline void BSP_CAN_SetMotionAllowed(bool allow) { assert(!allow); }
inline void BSP_CAN_DiscardPendingSlots() {}
