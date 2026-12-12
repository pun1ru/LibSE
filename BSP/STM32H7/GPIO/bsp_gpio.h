#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdint.h>

#include "stm32h7xx_hal.h"
#include "../../bsp_status.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} BSP_GPIO_Pin_t;

typedef struct {
    BSP_GPIO_Pin_t pin;
    uint32_t mode;
    uint32_t pull;
    uint32_t speed;
    uint32_t alternate;
} BSP_GPIO_Config_t;

typedef enum {
    BSP_GPIO_LEVEL_LOW = 0,
    BSP_GPIO_LEVEL_HIGH = 1
} BSP_GPIO_Level_t;

typedef struct {
    BSP_GPIO_Pin_t pin;
    BSP_GPIO_Level_t active_level;
} GpioInstance_t;

/*
 * Enable the AHB clock for a GPIO port.
 * Returns BSP_ERROR when port is NULL or not supported by STM32H7.
 */
BSP_StatusTypeDef BSP_GPIO_EnableClock(const BSP_GPIO_Pin_t *pin);

/*
 * Configure one or more pins on the same port.
 * mode/pull/speed use the STM32H7 HAL GPIO constants. alternate is used only
 * for alternate-function modes. The port clock is enabled automatically.
 */
BSP_StatusTypeDef BSP_GPIO_Init(const BSP_GPIO_Config_t *config);

/*
 * Reset the selected pins to their default state.
 */
BSP_StatusTypeDef BSP_GPIO_DeInit(const BSP_GPIO_Pin_t *pin);

void BSP_GPIO_Write(const BSP_GPIO_Pin_t *pin, BSP_GPIO_Level_t level);
BSP_GPIO_Level_t BSP_GPIO_Read(const BSP_GPIO_Pin_t *pin);
void BSP_GPIO_Toggle(const BSP_GPIO_Pin_t *pin);

/*
 * Helpers for pins configured as EXTI sources. The upper layer owns the
 * application-specific HAL_GPIO_EXTI_Callback implementation.
 */
void BSP_GPIO_ExtiClear(uint16_t pin);
void BSP_GPIO_ExtiHandle(uint16_t pin);

#endif
