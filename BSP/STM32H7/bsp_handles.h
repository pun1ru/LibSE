#ifndef BSP_HANDLES_H
#define BSP_HANDLES_H

#include "stm32h7xx_hal.h"

typedef FDCAN_HandleTypeDef BSP_CAN_Handle_t;
typedef UART_HandleTypeDef BSP_UART_Handle_t;
typedef SPI_HandleTypeDef BSP_SPI_Handle_t;
typedef TIM_HandleTypeDef BSP_Timer_Handle_t;

#endif
