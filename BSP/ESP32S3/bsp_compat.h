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

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HAL_OK = 0,
    HAL_ERROR = 1,
    HAL_BUSY = 2,
    HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

/* 毫秒节拍，对应 HAL_GetTick() */
uint32_t BSP_GetTickMs(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_COMPAT_H */
