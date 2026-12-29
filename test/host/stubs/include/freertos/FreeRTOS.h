/* Host-test stub: FreeRTOS primitives as no-ops, except the critical sections:
 * test_snapshot runs real threads. -DRB_TEST_NO_LOCK turns those off, to show it fails. */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "esp_attr.h"
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t TickType_t;
typedef void *TaskHandle_t;
#define pdFALSE 0
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY ((TickType_t)0xFFFFFFFFu)
#define portTICK_PERIOD_MS 1
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portYIELD_FROM_ISR(...) ((void)0)
#define tskNO_AFFINITY 0x7FFFFFFF
typedef struct
{
    char locked;
} portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {0}
#ifdef RB_TEST_NO_LOCK
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#else
#define portENTER_CRITICAL(mux) \
    while (__atomic_test_and_set(&(mux)->locked, __ATOMIC_ACQUIRE)) \
    {                                                               \
    }
#define portEXIT_CRITICAL(mux) __atomic_clear(&(mux)->locked, __ATOMIC_RELEASE)
#endif
