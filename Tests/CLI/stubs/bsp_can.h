/** @file bsp_can.h @author zzm @brief Observe motion interlock. */
#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "stm32h7xx.h"
inline bool Motion;
inline unsigned Discards;
inline void BSP_CAN_SetMotionAllowed(bool allow) { Motion = allow; }
inline void BSP_CAN_DiscardPendingSlots() { ++Discards; }
#endif
