#ifndef BSP_COMPAT_H
#define BSP_COMPAT_H

/*
 * ESP32-S3 BSP 兼容层：让上层沿用 STM32H7 BSP 的类型名和返回值。
 */
#include <stdint.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "../bsp_status.h"
#include "../bsp_critical.h"

#endif /* BSP_COMPAT_H */
