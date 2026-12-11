#ifndef BSP_STATUS_H
#define BSP_STATUS_H

/*
 * Status code shared by every BSP (STM32H7, ESP32S3).
 * Public BSP functions return this type instead of a vendor type such as
 * HAL_StatusTypeDef. The values match the STM32 HAL codes.
 */
typedef enum {
    BSP_OK = 0,
    BSP_ERROR = 1,
    BSP_BUSY = 2,
    BSP_TIMEOUT = 3
} BSP_StatusTypeDef;

#endif /* BSP_STATUS_H */
