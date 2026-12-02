#ifndef AUDIT_DEVICES_FDCAN_H
#define AUDIT_DEVICES_FDCAN_H

typedef struct { int number; } FDCAN_HandleTypeDef;

/* The tests run synchronously in a single host thread. */
#define __DMB() ((void) 0)

#endif
