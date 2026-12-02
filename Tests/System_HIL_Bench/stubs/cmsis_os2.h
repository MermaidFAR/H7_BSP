#ifndef HIL_CMSIS_OS2_H
#define HIL_CMSIS_OS2_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
typedef void *osThreadId_t;
typedef struct Hil_Message_Queue *osMessageQueueId_t;
typedef enum { osOK = 0, osErrorParameter = -4, osErrorResource = -3 } osStatus_t;
typedef struct osMessageQueueAttr_s osMessageQueueAttr_t;

osMessageQueueId_t osMessageQueueNew(uint32_t count, uint32_t size, const osMessageQueueAttr_t *attr);
osStatus_t osMessageQueuePut(osMessageQueueId_t queue, const void *message, uint8_t priority, uint32_t timeout);
osStatus_t osMessageQueueGet(osMessageQueueId_t queue, void *message, uint8_t *priority, uint32_t timeout);
uint32_t osThreadFlagsSet(osThreadId_t thread, uint32_t flags);
#ifdef __cplusplus
}
#endif
#endif
