#ifndef HOST_SEMPHR_H
#define HOST_SEMPHR_H
#include <stdint.h>
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef int StaticSemaphore_t;
typedef StaticSemaphore_t *SemaphoreHandle_t;
#define configTICK_RATE_HZ 1000U
#define __DMB() ((void)0)
TickType_t xTaskGetTickCount(void);
BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t handle, BaseType_t *woken);
BaseType_t xSemaphoreTake(SemaphoreHandle_t handle, TickType_t ticks);
#endif
