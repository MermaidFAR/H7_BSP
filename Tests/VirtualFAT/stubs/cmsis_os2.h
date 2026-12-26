#ifndef TEST_CMSIS_OS2_H
#define TEST_CMSIS_OS2_H
#include <stdint.h>
// Simulate the caller yielding to StorageTask on each mailbox wait.
using osThreadId_t = void *;
extern "C" osThreadId_t StorageTaskHandle;
extern "C" void Sys_Virtual_FAT_Service(void);
extern uint64_t Now;
inline int Worker, Client;
inline osThreadId_t Current = &Worker;
inline osThreadId_t osThreadGetId() { return Current; }
inline uint32_t osKernelGetTickCount() { return (uint32_t)(Now / 1000); }
inline uint32_t osKernelGetTickFreq() { return 1000; }
enum { osOK = 0 };
inline int osDelay(uint32_t ticks)
{
    Now += ticks * 1000;
    if (Current == &Client)
    {
        Current = &Worker;
        Sys_Virtual_FAT_Service();
        Current = &Client;
    }
    return osOK;
}
#endif
