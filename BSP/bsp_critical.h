#ifndef BSP_CRITICAL_H
#define BSP_CRITICAL_H

/*
 * Critical sections shared by every BSP and the layers above it.
 * Upper layers use BSP_CRITICAL_* instead of taskENTER_CRITICAL(), because
 * ESP-IDF's FreeRTOS requires a spinlock argument (dual core) while the
 * STM32 port does not.
 *
 *   BSP_CRITICAL_ENTER / EXIT                  called from a task
 *   BSP_CRITICAL_ENTER_FROM_ISR / EXIT_FROM_ISR  called from the receive callback
 *       (an interrupt on STM32H7, a task on ESP32S3; both are safe on ESP32S3)
 */
#ifdef ESP_PLATFORM

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"

extern portMUX_TYPE g_bsp_critical_lock;

#define BSP_CRITICAL_ENTER()           portENTER_CRITICAL_SAFE(&g_bsp_critical_lock)
#define BSP_CRITICAL_EXIT()            portEXIT_CRITICAL_SAFE(&g_bsp_critical_lock)
#define BSP_CRITICAL_ENTER_FROM_ISR()  (portENTER_CRITICAL_SAFE(&g_bsp_critical_lock), (UBaseType_t)0U)
#define BSP_CRITICAL_EXIT_FROM_ISR(s)  do { (void)(s); portEXIT_CRITICAL_SAFE(&g_bsp_critical_lock); } while (0)

#else

#include "FreeRTOS.h"
#include "task.h"

#define BSP_CRITICAL_ENTER()           taskENTER_CRITICAL()
#define BSP_CRITICAL_EXIT()            taskEXIT_CRITICAL()
#define BSP_CRITICAL_ENTER_FROM_ISR()  taskENTER_CRITICAL_FROM_ISR()
#define BSP_CRITICAL_EXIT_FROM_ISR(s)  taskEXIT_CRITICAL_FROM_ISR(s)

#endif

#endif /* BSP_CRITICAL_H */
